/**
 * REESE — Reese Bass synth plugin (.psyn)
 *
 * Free-running band-limited saws -> band-reject notch (freq, width, depth) ->
 * 24 dB/oct LP (key track, bipolar filter env, tempo-syncable LFO) -> 2x oversampled
 * tanh shaper (with bypass sub) -> LR4 crossover (mono lows, widened highs) ->
 * output high-pass + soft limiter.
 *
 * Build: make -C synth-plugin-sdk
 */

#include "psyn/psyn_cpp_bridge.h"
#include "PolySynth/sdk/SynthVoiceSDK.h"

#include <algorithm>
#include <array>
#include <cmath>

#ifdef REESE_SELF_TEST
#include <cstdio>
#endif

namespace polysynth
{

namespace
{

// Keep existing IDs stable for saved patches; editor order is defined in the layouts.
// IDs 28-30: comb Mix/Interval/Shift removed; reused for the notch filter.
enum class ReeseParamId : int
{
    // Oscillator
    kDetune1 = 0,
    kDetune2,
    kDetune3,
    kSubLevel,
    kSubOctave,
    // Filter
    kCutoff,
    kResonance,
    kKeyTrack,
    // Filter Env
    kFilterAttack,
    kFilterDecay,
    kFilterSustain,
    kFilterAmount,
    // LFO
    kLfoRate,
    kLfoSync,
    kLfoShape,
    kLfoDepth,
    // Shaper
    kDrive,
    kTone,
    kDryWet,
    kCrossover,
    kWidening,
    // Voice
    kAmpAttack,
    kAmpDecay,
    kAmpSustain,
    kAmpRelease,
    kPlayMode,
    kGlide,
    kVolume,
    kNotchFreq,
    kNotchWidth,
    kNotchResonance,
};

enum class AdsrStage : uint8_t
{
    kIdle = 0,
    kAttack,
    kDecay,
    kSustain,
    kRelease,
};

static constexpr std::array<const char*, 6> kSyncNames = { "Free", "1 bar", "1/2", "1/4", "1/8", "1/16" };
static constexpr std::array<float, 6> kSyncCyclesPerBeat = { 0.0f, 0.25f, 0.5f, 1.0f, 2.0f, 4.0f };
static constexpr std::array<const char*, 3> kLfoShapeNames = { "Triangle", "Saw", "Square" };

static constexpr float kWidthDelaySamples = 353.0f; // ~8 ms Haas delay for the widened highs
static constexpr int kWidthBufSize = 512;           // power of two, > kWidthDelaySamples

using sdk::fastPow2;
using sdk::fastSine;
using sdk::kSampleRate;
using sdk::noteToFreq;

inline float wrapPhase(float x)
{
    return (x >= 1.0f) ? x - 1.0f : x;
}

// PolyBLEP removes the discontinuity that otherwise aliases when a saw wraps.
inline float saw(float phase, float increment)
{
    float correction = 0.0f;
    if (phase < increment)
    {
        const float t = phase / increment;
        correction = 2.0f * t - t * t - 1.0f;
    }
    else if (phase > 1.0f - increment)
    {
        const float t = (phase - 1.0f) / increment;
        correction = t * t + 2.0f * t + 1.0f;
    }
    return 2.0f * phase - 1.0f - correction;
}

inline float fastTanh(float x)
{
    const float xc = std::clamp(x, -3.0f, 3.0f);
    const float x2 = xc * xc;
    return xc * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/// Fast tan(pi * x) for TPT filter warping, valid for x in [0, 0.45].
inline float fastTanPi(float x)
{
    const float xc = std::clamp(x, 0.0002f, 0.44f);
    const float s = fastSine(xc * 0.5f);
    const float c = fastSine(0.25f - xc * 0.5f);
    return s / std::max(0.05f, c);
}

/// One-pole smoothing coefficient for a time constant in seconds.
inline float timeToCoeff(float timeSec)
{
    return 1.0f - fastPow2(-1.442695f / (std::max(timeSec, 0.002f) * kSampleRate));
}

/// TPT-style 2-pole low-pass; states stay continuous during sweeps.
struct Svf2
{
    float ic1 = 0.0f;
    float ic2 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
    float a3 = 0.0f;

    void set(float g, float k)
    {
        a1 = 1.0f / (1.0f + g * (g + k));
        a2 = g * a1;
        a3 = g * a2;
    }

    float process(float in)
    {
        const float v3 = in - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        return v2;
    }
};

/// Band-reject biquad; width 0 narrow (Q=10), 1 wide (Q=0.7).
struct Notch2
{
    float b0 = 1.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
    float z1 = 0.0f;
    float z2 = 0.0f;
    bool active = false;

    void set(float cycles, float width)
    {
        active = cycles < 0.44f;
        if (!active)
        {
            z1 = 0.0f;
            z2 = 0.0f;
            return;
        }
        const float sinW = fastSine(cycles);
        const float cosW = fastSine(cycles + 0.25f);
        const float q = 10.0f - 9.3f * std::clamp(width, 0.0f, 1.0f);
        const float alpha = sinW / (2.0f * q);
        const float invA0 = 1.0f / (1.0f + alpha);
        b0 = invA0;
        b1 = -2.0f * cosW * invA0;
        b2 = invA0;
        a1 = b1;
        a2 = (1.0f - alpha) * invA0;
    }

    float process(float in)
    {
        if (!active)
        {
            return in;
        }
        const float out = b0 * in + z1;
        z1 = b1 * in - a1 * out + z2;
        z2 = b2 * in - a2 * out;
        return out;
    }
};

struct Envelope
{
    AdsrStage stage = AdsrStage::kIdle;
    float value = 0.0f;

    void gate() { stage = AdsrStage::kAttack; }
    void release()
    {
        if (stage != AdsrStage::kIdle)
        {
            stage = AdsrStage::kRelease;
        }
    }

    float tick(float attackInc, float decayCoeff, float sustain, float releaseCoeff)
    {
        switch (stage)
        {
            case AdsrStage::kAttack:
                value += attackInc;
                if (value >= 1.0f)
                {
                    value = 1.0f;
                    stage = AdsrStage::kDecay;
                }
                break;
            case AdsrStage::kDecay:
                value += (sustain - value) * decayCoeff;
                if (std::fabs(value - sustain) < 0.0005f)
                {
                    value = sustain;
                    stage = AdsrStage::kSustain;
                }
                break;
            case AdsrStage::kSustain:
                value = sustain;
                break;
            case AdsrStage::kRelease:
                value -= value * releaseCoeff;
                if (value < 0.0001f)
                {
                    value = 0.0f;
                    stage = AdsrStage::kIdle;
                }
                break;
            case AdsrStage::kIdle:
                break;
        }
        return value;
    }
};

} // namespace

class ReeseSynthVoice : public sdk::CustomSynthVoice<ReeseSynthVoice, ReeseParamId>
{
  public:
    ReeseSynthVoice() = default;

#ifdef REESE_SELF_TEST
    static int selfTest()
    {
        int failures = 0;
        auto check = [&](bool passed, const char* name)
        {
            std::printf("%s: %s\n", passed ? "PASS" : "FAIL", name);
            failures += !passed;
        };
        InstrumentVoiceContext ctx{};
        ctx.tempo = 120.0f;
        std::array<float, kAudioBufferSize> left{}, right{};
        AudioBufferStereoRef out{ AudioBufferRef(left), AudioBufferRef(right) };

        // A sub-only held note isolates gain clicks from saw edges and filters.
        ReeseSynthVoice voice;
        voice.subLevel = 1.0f;
        voice.subOctaveMult = 1.0f;
        voice.cutoff = 20.0f;
        voice.notchResonance = 0.0f;
        voice.filterAmount = 0.0f;
        voice.keyTrack = 0.0f;
        voice.lfoDepth = 0.0f;
        voice.dryWet = 0.0f;
        voice.widening = 0.0f;
        voice.onNoteOn(ctx, 45, 1.0f, false);
        for (int i = 0; i < 100; ++i) voice.renderVoiceAudio(ctx, out);
        const float previous = left.back();
        voice.onNoteOn(ctx, 45, 0.1f, true);
        voice.renderVoiceAudio(ctx, out);
        check(std::fabs(left.front() - previous) < 0.025f,
              "legato velocity change has no gain step");

        ReeseSynthVoice glide;
        glide.onNoteOn(ctx, 33, 1.0f, false);
        for (int i = 0; i < 100; ++i) glide.renderVoiceAudio(ctx, out);
        const float phase = glide.subPhase;
        glide.onNoteOn(ctx, 69, 1.0f, true);
        glide.renderVoiceAudio(ctx, out);
        const float oldAdvance = sdk::noteToFreq(33) * glide.subOctaveMult *
                                 static_cast<float>(kAudioBufferSize) / kSampleRate;
        check(std::fabs(wrapPhase(glide.subPhase - phase + 1.0f) - oldAdvance) > 0.001f,
              "glide updates oscillator pitch within the block");

        ReeseSynthVoice reference, swept;
        reference.dryWet = swept.dryWet = 0.0f;
        reference.subLevel = swept.subLevel = 0.0f;
        reference.filterAmount = swept.filterAmount = 0.0f;
        reference.lfoDepth = swept.lfoDepth = 0.0f;
        reference.onNoteOn(ctx, 43, 1.0f, false);
        swept.onNoteOn(ctx, 43, 1.0f, false);
        for (int i = 0; i < 100; ++i)
        {
            reference.renderVoiceAudio(ctx, out);
            swept.renderVoiceAudio(ctx, out);
        }
        reference.renderVoiceAudio(ctx, out);
        const float unchanged = left.front();
        swept.cutoff = 12000.0f;
        swept.notchFreq = 8000.0f;
        swept.resonance = 1.0f;
        swept.renderVoiceAudio(ctx, out);
        check(std::fabs(left.front() - unchanged) < 0.002f,
              "filter knob jump is smoothed at the next block boundary");

        auto notchEnergy = [](float width, float depth, float frequency)
        {
            Notch2 filter;
            filter.set(220.0f / kSampleRate, width);
            float energy = 0.0f;
            for (int i = 0; i < 16384; ++i)
            {
                const float input = fastSine(static_cast<float>(i) * frequency / kSampleRate);
                const float output = input + (filter.process(input) - input) * depth;
                if (i >= 8192) energy += output * output;
            }
            return energy;
        };
        check(notchEnergy(0.0f, 1.0f, 220.0f) < notchEnergy(0.0f, 0.0f, 220.0f) * 0.001f,
              "full-depth notch rejects its center frequency");
        check(notchEnergy(1.0f, 1.0f, 250.0f) < notchEnergy(0.0f, 1.0f, 250.0f) * 0.25f,
              "wider notch rejects more neighboring frequencies");
        check(std::fabs(saw(0.00001f, 0.01f) - saw(0.99999f, 0.01f)) < 0.01f,
              "band-limited saw has no hard wrap discontinuity");

        ReeseSynthVoice ringing;
        ringing.cutoff = 1000.0f;
        ringing.resonance = 1.0f;
        ringing.notchResonance = 0.0f;
        ringing.subLevel = 0.0f;
        ringing.filterAmount = 0.0f;
        ringing.lfoDepth = 0.0f;
        ringing.keyTrack = 0.0f;
        ringing.dryWet = 0.0f;
        ringing.onNoteOn(ctx, 43, 1.0f, false);
        bool finite = true;
        for (int block = 0; block < 500; ++block)
        {
            ringing.cutoff = (block & 1) ? 12000.0f : 40.0f;
            ringing.notchFreq = (block & 1) ? 40.0f : 12000.0f;
            ringing.renderVoiceAudio(ctx, out);
            for (float sample : left) finite &= std::isfinite(sample) && std::fabs(sample) <= 1.0f;
            finite &= std::isfinite(ringing.filter1.ic1) && std::fabs(ringing.filter1.ic1) < 20.0f;
            finite &= std::isfinite(ringing.notch.z2) && std::fabs(ringing.notch.z2) < 20.0f;
        }
        check(finite, "extreme held-note filter sweeps remain finite and bounded");

        voice.ampReleaseSec = 0.01f;
        voice.onNoteOff(ctx, 45);
        for (int i = 0; i < 100 && voice.isActive(); ++i) voice.renderVoiceAudio(ctx, out);
        check(!voice.isActive() && std::fabs(left.back()) < 0.0001f,
              "release reaches silence before voice sleep");
        return failures;
    }
#endif

    bool isActive() final { return ampEnv.stage != AdsrStage::kIdle; }

    void tickIdle(const InstrumentVoiceContext& ctx) final
    {
        const float blockDt = static_cast<float>(kAudioBufferSize) / kSampleRate;
        lfoPhase = wrapPhase(lfoPhase + lfoFrequency(ctx) * blockDt);
    }

    void onNoteOn(const InstrumentVoiceContext& /*ctx*/,
                  note_t note,
                  float velocity,
                  bool isLegatoStep) final
    {
        const float target = static_cast<float>(note);
        if (!hasPlayedAnyNote || glideTimeSec <= 0.001f ||
            (playMode == PlayMode::kLegato && !isLegatoStep))
        {
            currentNote = target;
        }
        targetNote = target;
        hasPlayedAnyNote = true;
        targetVelocity = velocity;

        if (!isLegatoStep || ampEnv.stage == AdsrStage::kIdle ||
            ampEnv.stage == AdsrStage::kRelease)
        {
            ampEnv.gate();
            filterEnv.gate();
        }
    }

    void onNoteOff(const InstrumentVoiceContext& /*ctx*/, note_t /*note*/) final
    {
        ampEnv.release();
        filterEnv.release();
    }

    void renderVoiceAudio(const InstrumentVoiceContext& ctx,
                          AudioBufferStereoRef outputBuffer) final
    {
        auto outL = outputBuffer[0];
        auto outR = outputBuffer[1];
        if (ampEnv.stage == AdsrStage::kIdle)
        {
            tickIdle(ctx);
            std::fill(outL.begin(), outL.end(), 0.0f);
            std::fill(outR.begin(), outR.end(), 0.0f);
            return;
        }

        const float invSr = 1.0f / kSampleRate;
        const float lfoIncrement = lfoFrequency(ctx) * invSr;
        const float smoothCoeff = timeToCoeff(0.003f);
        // Same static Q as the plain filter: k = 2 - 1.95r (less resonance, warmer).
        const float lpDamping = 2.0f - 1.95f * std::clamp(resonance, 0.0f, 1.0f);
        // Same static Q as the plain filter, re-normalized for the band-reject.
        const float notchWidthDamping = std::clamp(notchWidth, 0.0f, 1.0f);
        const float notchDepth = std::clamp(notchResonance, 0.0f, 1.0f);

        const float xoverG = fastTanPi(crossoverHz * invSr);
        xover1.set(xoverG, 1.4142f);
        xover2.set(xoverG, 1.4142f);

        const float ampAttackInc = invSr / std::max(ampAttackSec, 0.001f);
        const float ampDecayCoeff = timeToCoeff(ampDecaySec);
        const float ampReleaseCoeff = timeToCoeff(ampReleaseSec);
        const float fltAttackInc = invSr / std::max(filterAttackSec, 0.001f);
        const float fltDecayCoeff = timeToCoeff(filterDecaySec);
        const float glideCoeff = glideTimeSec > 0.001f ? timeToCoeff(glideTimeSec) : 1.0f;

        const float driveGain = fastPow2(driveDb * (1.0f / 6.0206f));
        const float toneCoeff = std::min(1.0f, 6.2832f * 500.0f * fastPow2(tone * 6.0f) * invSr);
        const float hpCoeff = 6.2832f * 28.0f * invSr;

        for (size_t i = 0; i < kAudioBufferSize; ++i)
        {
            currentNote += (targetNote - currentNote) * glideCoeff;

            const float amp =
              ampEnv.tick(ampAttackInc, ampDecayCoeff, ampSustain, ampReleaseCoeff);
            filterEnv.tick(fltAttackInc, fltDecayCoeff, filterSustain, ampReleaseCoeff);

            lfoPhase = wrapPhase(lfoPhase + lfoIncrement);
            if ((i & 7) == 0)
            {
                const float lfoValue = lfoShape == 0 ? 4.0f * std::fabs(lfoPhase - 0.5f) - 1.0f :
                                       lfoShape == 1 ? 2.0f * lfoPhase - 1.0f :
                                       lfoPhase < 0.5f ? -1.0f : 1.0f;
                const float envOctaves = filterAmount * filterEnv.value * 4.0f;
                const float keyOctaves = (currentNote - 60.0f) * (1.0f / 12.0f) * keyTrack;
                const float cutoffHz = std::clamp(
                  cutoff * fastPow2(keyOctaves + envOctaves + lfoDepth * lfoValue * 2.0f),
                  20.0f, 12000.0f);
                const float notchHz = std::clamp(notchFreq * fastPow2(envOctaves), 20.0f, 12000.0f);
                targetLpG = fastTanPi(cutoffHz * invSr);
                targetNotchCycles = notchHz * invSr;
            }
            smoothLpG += (targetLpG - smoothLpG) * smoothCoeff;
            smoothNotchCycles += (targetNotchCycles - smoothNotchCycles) * smoothCoeff;
            smoothLpDamping += (lpDamping - smoothLpDamping) * smoothCoeff;
            smoothNotchWidth += (notchWidthDamping - smoothNotchWidth) * smoothCoeff;
            smoothNotchDepth += (notchDepth - smoothNotchDepth) * smoothCoeff;
            velocityGain += (targetVelocity - velocityGain) * smoothCoeff;
            smoothVolume += (volumeMult - smoothVolume) * smoothCoeff;
            filter1.set(smoothLpG, smoothLpDamping);
            filter2.set(smoothLpG, 1.4142f);
            notch.set(smoothNotchCycles, smoothNotchWidth);

            const float freq = noteToFreq(static_cast<note_t>(0), currentNote + pitchBendSemitones);
            const float inc0 = std::min(freq * detune[0] * invSr, 0.45f);
            const float inc1 = std::min(freq * detune[1] * invSr, 0.45f);
            const float inc2 = std::min(freq * detune[2] * invSr, 0.45f);
            const float incSub = std::min(freq * subOctaveMult * invSr, 0.45f);

            // Oscillator phases free-run: never reset on note-on.
            phase0 = wrapPhase(phase0 + inc0);
            phase1 = wrapPhase(phase1 + inc1);
            phase2 = wrapPhase(phase2 + inc2);
            subPhase = wrapPhase(subPhase + incSub);
            const float saws = (saw(phase0, inc0) + saw(phase1, inc1) + saw(phase2, inc2)) *
                               (1.0f / 3.0f);

            // Notch -> depth mix -> LP.
            const float notched = notch.process(saws);
            const float notchedDepth = saws + (notched - saws) * smoothNotchDepth;
            const float filtered = filter2.process(filter1.process(notchedDepth));

            // Sub bypasses detune and filter.
            const float pre = filtered + fastSine(subPhase) * subLevel;

            // 2x oversampled shaper (linear-interpolated midpoint).
            const float mid = 0.5f * (prevPre + pre);
            const float shaped =
              0.5f * (fastTanh(mid * driveGain) + fastTanh(pre * driveGain));
            prevPre = pre;
            toneState += (shaped - toneState) * toneCoeff;
            const float mixed = pre + (toneState - pre) * dryWet;

            // LR4-style split: mono lows, widened highs.
            const float low = xover2.process(xover1.process(mixed));
            const float high = mixed - low;
            const int readIdx = (widthPos + kWidthBufSize - static_cast<int>(kWidthDelaySamples)) &
                                (kWidthBufSize - 1);
            const float delayed = widthBuf[readIdx];
            widthBuf[widthPos] = high;
            widthPos = (widthPos + 1) & (kWidthBufSize - 1);

            float left = low + high;
            float right = low + high * (1.0f - widening) + delayed * widening;

            hpL += (left - hpL) * hpCoeff;
            hpR += (right - hpR) * hpCoeff;
            left -= hpL;
            right -= hpR;

            // Apply the amp after the DC blocker so its tail cannot click at voice sleep.
            const float gain = amp * velocityGain * smoothVolume;
            outL[i] = fastTanh(left * gain);
            outR[i] = fastTanh(right * gain);
        }
    }

    void renderVoiceAudio(const InstrumentVoiceContext& ctx,
                          [[maybe_unused]] std::optional<AudioBufferStereoRef> inputBuffer,
                          AudioBufferStereoRef outputBuffer,
                          std::span<AudioBufferRef> /*auxOutBuffer*/)
    {
        renderVoiceAudio(ctx, outputBuffer);
    }

    static void createMetadata(const Patch& /*patch*/, Patch::Metadata& metadata)
    {
        using namespace polysynth::sdk;

        metadata.params.resize(enumutil::EnumMax<ReeseParamId>::value + 1);
        metadata.params.shrink_to_fit();

        if (paramHandlers.empty())
        {
            paramHandlers.resize(enumutil::EnumMax<ReeseParamId>::value + 1);
        }

        ParamHelper<ReeseSynthVoice> helper(metadata, paramHandlers);

        // ---------------------------------------------------------------- Oscillator
        helper.addParam(
          *ReeseParamId::kDetune1,
          {
            .displayName = "Saw 1 Detune",
            .defaultValue = 12.0f,
            .minValue = -50.0f,
            .maxValue = 50.0f,
            .midiCC = *MidiCCs::kOscParam0,
            .valueFormatter = createCentsFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.detune[0] = fastPow2(*val * (1.0f / 1200.0f)); });

        helper.addParam(
          *ReeseParamId::kDetune2,
          {
            .displayName = "Saw 2 Detune",
            .defaultValue = 0.0f,
            .minValue = -50.0f,
            .maxValue = 50.0f,
            .midiCC = *MidiCCs::kOscParam0 + 1,
            .valueFormatter = createCentsFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.detune[1] = fastPow2(*val * (1.0f / 1200.0f)); });

        helper.addParam(
          *ReeseParamId::kDetune3,
          {
            .displayName = "Saw 3 Detune",
            .defaultValue = -12.0f,
            .minValue = -50.0f,
            .maxValue = 50.0f,
            .midiCC = *MidiCCs::kOscParam0 + 2,
            .valueFormatter = createCentsFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.detune[2] = fastPow2(*val * (1.0f / 1200.0f)); });

        helper.addParam(
          *ReeseParamId::kSubLevel,
          {
            .displayName = "Sub Level",
            .defaultValue = 0.7f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kOscParam0 + 3,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.subLevel = *val; });

        helper.addParam(
          *ReeseParamId::kSubOctave,
          {
            .displayName = "Sub Octave",
            .defaultValue = -1.0f,
            .minValue = -2.0f,
            .maxValue = 0.0f,
            .midiCC = *MidiCCs::kOscParam0 + 4,
            .valueFormatter = [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:d} oct", static_cast<int>(std::lround(value))); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.subOctaveMult = fastPow2(std::round(*val)); });

        // ---------------------------------------------------------------- Filter
        helper.addParam(
          *ReeseParamId::kCutoff,
          {
            .displayName = "Cutoff",
            .defaultValue = 500.0f,
            .minValue = 40.0f,
            .maxValue = 10000.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kFilterCutoff,
            .valueFormatter = createFrequencyFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.cutoff = *val; });

        helper.addParam(
          *ReeseParamId::kResonance,
          {
            .displayName = "Resonance",
            .defaultValue = 0.4f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kFilterResonance,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.resonance = *val; });

        helper.addParam(
          *ReeseParamId::kNotchFreq,
          {
            .displayName = "Notch Freq",
            .defaultValue = 220.0f,
            .minValue = 40.0f,
            .maxValue = 12000.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .valueFormatter = createFrequencyFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.notchFreq = *val; });

        helper.addParam(
          *ReeseParamId::kNotchWidth,
          {
            .displayName = "Notch Width",
            .defaultValue = 1.0f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.notchWidth = *val; });

        helper.addParam(
          *ReeseParamId::kNotchResonance,
          {
            .displayName = "Notch Resonance",
            .defaultValue = 1.0f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.notchResonance = *val; });

        helper.addParam(
          *ReeseParamId::kKeyTrack,
          {
            .displayName = "Key Track",
            .defaultValue = 0.5f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kOscParam0 + 5,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.keyTrack = *val; });

        // ---------------------------------------------------------------- Filter Env
        helper.addParam(
          *ReeseParamId::kFilterAttack,
          {
            .displayName = "Filter Attack",
            .defaultValue = 0.0f,
            .minValue = 0.0f,
            .maxValue = 5.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kFilterEnvAttack,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.filterAttackSec = *val; });

        helper.addParam(
          *ReeseParamId::kFilterDecay,
          {
            .displayName = "Filter Decay",
            .defaultValue = 0.3f,
            .minValue = 0.01f,
            .maxValue = 5.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kFilterEnvDecay,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.filterDecaySec = *val; });

        helper.addParam(
          *ReeseParamId::kFilterSustain,
          {
            .displayName = "Filter Sustain",
            .defaultValue = 0.0f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kFilterEnvSustain,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.filterSustain = *val; });

        helper.addParam(
          *ReeseParamId::kFilterAmount,
          {
            .displayName = "Filter Env Amt",
            .defaultValue = 0.3f,
            .minValue = -1.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kFilterEnvAmount,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.filterAmount = *val; });

        // ---------------------------------------------------------------- LFO
        helper.addParam(
          *ReeseParamId::kLfoRate,
          {
            .displayName = "LFO Rate",
            .defaultValue = 2.0f,
            .minValue = 0.1f,
            .maxValue = 20.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kLfo1Frequency,
            .valueFormatter = createFrequencyFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.lfoRateHz = *val; });

        helper.addParam(
          *ReeseParamId::kLfoSync,
          {
            .displayName = "LFO Sync",
            .defaultValue = 3,
            .minValue = 0,
            .maxValue = static_cast<Patch::paramvalue_short_t>(kSyncNames.size() - 1),
            .isEnum = true,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            {
                return std::string(
                  kSyncNames[std::clamp<int>(static_cast<int>(std::lround(value)), 0, 5)]);
            },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.lfoSyncIdx = std::clamp<int>(static_cast<int>(std::lround(*val)), 0, 5); });

        helper.addParam(
          *ReeseParamId::kLfoShape,
          {
            .displayName = "LFO Shape",
            .defaultValue = 0,
            .minValue = 0,
            .maxValue = static_cast<Patch::paramvalue_short_t>(kLfoShapeNames.size() - 1),
            .isEnum = true,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            {
                return std::string(
                  kLfoShapeNames[std::clamp<int>(static_cast<int>(std::lround(value)), 0, 2)]);
            },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.lfoShape = std::clamp<int>(static_cast<int>(std::lround(*val)), 0, 2); });

        helper.addParam(
          *ReeseParamId::kLfoDepth,
          {
            .displayName = "LFO Depth",
            .defaultValue = 0.15f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kFilterLfoAmount,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.lfoDepth = *val; });

        // ---------------------------------------------------------------- Shaper
        helper.addParam(
          *ReeseParamId::kDrive,
          {
            .displayName = "Drive",
            .defaultValue = 9.0f,
            .minValue = 0.0f,
            .maxValue = 24.0f,
            .midiCC = *MidiCCs::kOscParam0 + 6,
            .valueFormatter = [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.driveDb = *val; });

        helper.addParam(
          *ReeseParamId::kTone,
          {
            .displayName = "Tone",
            .defaultValue = 0.7f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kOscParam0 + 7,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.tone = *val; });

        helper.addParam(
          *ReeseParamId::kDryWet,
          {
            .displayName = "Dry / Wet",
            .defaultValue = 1.0f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kOscParam0 + 8,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.dryWet = *val; });

        helper.addParam(
          *ReeseParamId::kCrossover,
          {
            .displayName = "Mono Below",
            .defaultValue = 120.0f,
            .minValue = 40.0f,
            .maxValue = 500.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kOscParam0 + 9,
            .valueFormatter = createFrequencyFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.crossoverHz = *val; });

        helper.addParam(
          *ReeseParamId::kWidening,
          {
            .displayName = "Widening",
            .defaultValue = 0.5f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kOscParam0 + 10,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.widening = *val; });

        // ---------------------------------------------------------------- Voice
        helper.addParam(
          *ReeseParamId::kAmpAttack,
          {
            .displayName = "Amp Attack",
            .defaultValue = 0.005f,
            .minValue = 0.001f,
            .maxValue = 5.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kAmpEnvAttack,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.ampAttackSec = *val; });

        helper.addParam(
          *ReeseParamId::kAmpDecay,
          {
            .displayName = "Amp Decay",
            .defaultValue = 0.5f,
            .minValue = 0.01f,
            .maxValue = 5.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kAmpEnvDecay,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.ampDecaySec = *val; });

        helper.addParam(
          *ReeseParamId::kAmpSustain,
          {
            .displayName = "Amp Sustain",
            .defaultValue = 0.8f,
            .minValue = 0.0f,
            .maxValue = 1.0f,
            .midiCC = *MidiCCs::kAmpEnvSustain,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.ampSustain = *val; });

        helper.addParam(
          *ReeseParamId::kAmpRelease,
          {
            .displayName = "Amp Release",
            .defaultValue = 0.3f,
            .minValue = 0.01f,
            .maxValue = 5.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .midiCC = *MidiCCs::kAmpEnvRelease,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.ampReleaseSec = *val; });

        helper.addParam(
          *ReeseParamId::kPlayMode,
          {
            .displayName = "Play Mode",
            .defaultValue = 2,
            .minValue = 0,
            .maxValue = 2,
            .isEnum = true,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            {
                constexpr std::array kModes = { "Always", "Overlap", "Legato" };
                return std::string(kModes.at(std::clamp<int>(std::lround(value), 0, 2)));
            },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.playMode = static_cast<PlayMode>(std::clamp<int>(std::lround(*val), 0, 2)); });

        helper.addParam(
          *ReeseParamId::kGlide,
          {
            .displayName = "Glide",
            .defaultValue = 0.08f,
            .minValue = 0.0f,
            .maxValue = 0.3f,
            .midiCC = *MidiCCs::kOscParam0 + 11,
            .valueFormatter = createTimeFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.glideTimeSec = *val; });

        helper.addParam(
          *ReeseParamId::kVolume,
          {
            .displayName = "Volume",
            .defaultValue = 1.0f,
            .minValue = 0.0f,
            .maxValue = 2.0f,
            .macroOperation = Patch::Metadata::Param::MacroOperation::kMult,
            .valueFormatter = createPercentFormatter(),
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.volumeMult = *val; });

        // ---------------------------------------------------------------- Layouts
        auto param = [](ReeseParamId id)
        { return EditorElement{ .type = EditorElement::Type::kParam, .id = *id }; };

        metadata.layout33 = Patch::Metadata::EditorLayout{
            .sections = {
              {
                .name = "Oscillator",
                .shortName = "Osc",
                .subsections = {
                  {
                    .name = "Saws",
                    .elements = { param(ReeseParamId::kDetune1),
                                  param(ReeseParamId::kDetune2),
                                  param(ReeseParamId::kDetune3) },
                  },
                  {
                    .name = "Sub",
                    .elements = { param(ReeseParamId::kSubLevel),
                                  param(ReeseParamId::kSubOctave) },
                  },
                },
              },
              {
                .name = "Filter",
                .shortName = "Filter",
                .subsections = {
                  {
                    .name = "Notch",
                    .elements = { param(ReeseParamId::kNotchFreq),
                                  param(ReeseParamId::kNotchWidth),
                                  param(ReeseParamId::kNotchResonance) },
                  },
                  {
                    .name = "Low-pass",
                    .elements = { param(ReeseParamId::kCutoff),
                                  param(ReeseParamId::kResonance),
                                  param(ReeseParamId::kKeyTrack) },
                  },
                  {
                    .name = "Envelope",
                    .elements = { param(ReeseParamId::kFilterAttack),
                                  param(ReeseParamId::kFilterDecay),
                                  param(ReeseParamId::kFilterSustain),
                                  param(ReeseParamId::kFilterAmount) },
                  },
                },
              },
              {
                .name = "LFO",
                .shortName = "LFO",
                .subsections = {
                  {
                    .elements = { param(ReeseParamId::kLfoRate),
                                  param(ReeseParamId::kLfoSync),
                                  param(ReeseParamId::kLfoShape),
                                  param(ReeseParamId::kLfoDepth) },
                  },
                },
              },
              {
                .name = "Shaper",
                .shortName = "Shaper",
                .subsections = {
                  {
                    .name = "Distortion",
                    .elements = { param(ReeseParamId::kDrive),
                                  param(ReeseParamId::kTone),
                                  param(ReeseParamId::kDryWet) },
                  },
                  {
                    .name = "Stereo",
                    .elements = { param(ReeseParamId::kCrossover),
                                  param(ReeseParamId::kWidening) },
                  },
                },
              },
              {
                .name = "Voice",
                .shortName = "Voice",
                .subsections = {
                  {
                    .name = "Amp",
                    .elements = { param(ReeseParamId::kAmpAttack),
                                  param(ReeseParamId::kAmpDecay),
                                  param(ReeseParamId::kAmpSustain),
                                  param(ReeseParamId::kAmpRelease) },
                  },
                  {
                    .name = "Play",
                    .elements = { param(ReeseParamId::kPlayMode),
                                  param(ReeseParamId::kGlide),
                                  param(ReeseParamId::kVolume) },
                  },
                },
              },
            },
        };

        metadata.layoutFlat = Patch::Metadata::EditorLayout{
            .sections = {
              {
                .name = "Oscillator",
                .shortName = "Osc",
                .elements = { param(ReeseParamId::kDetune1),
                              param(ReeseParamId::kDetune2),
                              param(ReeseParamId::kDetune3),
                              param(ReeseParamId::kSubLevel),
                              param(ReeseParamId::kSubOctave) },
              },
              {
                .name = "Filter",
                .shortName = "Filter",
                .elements = { param(ReeseParamId::kNotchFreq),
                              param(ReeseParamId::kNotchWidth),
                              param(ReeseParamId::kNotchResonance),
                              param(ReeseParamId::kCutoff),
                              param(ReeseParamId::kResonance),
                              param(ReeseParamId::kKeyTrack) },
              },
              {
                .name = "Filter Env",
                .shortName = "F.Env",
                .elements = { param(ReeseParamId::kFilterAttack),
                              param(ReeseParamId::kFilterDecay),
                              param(ReeseParamId::kFilterSustain),
                              param(ReeseParamId::kFilterAmount) },
              },
              {
                .name = "LFO",
                .shortName = "LFO",
                .elements = { param(ReeseParamId::kLfoRate),
                              param(ReeseParamId::kLfoSync),
                              param(ReeseParamId::kLfoShape),
                              param(ReeseParamId::kLfoDepth) },
              },
              {
                .name = "Shaper",
                .shortName = "Shaper",
                .elements = { param(ReeseParamId::kDrive),
                              param(ReeseParamId::kTone),
                              param(ReeseParamId::kDryWet),
                              param(ReeseParamId::kCrossover),
                              param(ReeseParamId::kWidening) },
              },
              {
                .name = "Voice",
                .shortName = "Voice",
                .elements = { param(ReeseParamId::kAmpAttack),
                              param(ReeseParamId::kAmpDecay),
                              param(ReeseParamId::kAmpSustain),
                              param(ReeseParamId::kAmpRelease),
                              param(ReeseParamId::kPlayMode),
                              param(ReeseParamId::kGlide),
                              param(ReeseParamId::kVolume) },
              },
            },
        };

        metadata.layout23 = metadata.layoutFlat;

        metadata.initDefaultMacros = [](auto& macros)
        {
            macros[0] = Patch::Metadata::Macro{
                .displayName = "Cutoff",
                .modifiers = {
                  { *ReeseParamId::kCutoff, 1.0f },
                  { *ReeseParamId::kResonance, 0.3f },
                },
                .bipolar = true,
            };
            macros[1] = Patch::Metadata::Macro{
                .displayName = "Growl",
                .modifiers = {
                  { *ReeseParamId::kLfoDepth, 1.0f },
                  { *ReeseParamId::kFilterAmount, 0.5f },
                },
                .bipolar = false,
            };
            macros[2] = Patch::Metadata::Macro{
                .displayName = "Drive",
                .modifiers = {
                  { *ReeseParamId::kDrive, 1.0f },
                },
                .bipolar = false,
            };
            macros[3] = Patch::Metadata::Macro{
                .displayName = "Detune",
                .modifiers = {
                  { *ReeseParamId::kDetune1, 1.0f },
                  { *ReeseParamId::kDetune3, -1.0f },
                },
                .bipolar = true,
            };
            macros[4] = Patch::Metadata::Macro{
                .displayName = "Sub",
                .modifiers = {
                  { *ReeseParamId::kSubLevel, 1.0f },
                },
                .bipolar = true,
            };
            macros[5] = Patch::Metadata::Macro{
                .displayName = "Width",
                .modifiers = {
                  { *ReeseParamId::kWidening, 1.0f },
                },
                .bipolar = false,
            };

            macros[*Patch::SystemMacroId::kVelocity].modifiers = {
                { *ReeseParamId::kVolume, 1.0f },
            };
        };

        metadata.outputChannels = Patch::Metadata::OutputChannels::kStereo;
    }

  private:
    float lfoFrequency(const InstrumentVoiceContext& ctx) const
    {
        return lfoSyncIdx == 0 ? lfoRateHz : ctx.tempo * (1.0f / 60.0f) * kSyncCyclesPerBeat[lfoSyncIdx];
    }

    // Oscillator
    float detune[3] = { 1.0069f, 1.0f, 0.9931f };
    float subLevel = 0.7f;
    float subOctaveMult = 0.5f;

    // Filter
    float notchFreq = 220.0f;
    float notchWidth = 1.0f;
    float notchResonance = 1.0f;
    float cutoff = 500.0f;
    float resonance = 0.4f;
    float keyTrack = 0.5f;

    // Filter envelope
    float filterAttackSec = 0.0f;
    float filterDecaySec = 0.3f;
    float filterSustain = 0.0f;
    float filterAmount = 0.3f;

    // LFO
    float lfoRateHz = 2.0f;
    int lfoSyncIdx = 3;
    int lfoShape = 0;
    float lfoDepth = 0.15f;

    // Shaper
    float driveDb = 9.0f;
    float tone = 0.7f;
    float dryWet = 1.0f;
    float crossoverHz = 120.0f;
    float widening = 0.5f;

    // Voice
    float ampAttackSec = 0.005f;
    float ampDecaySec = 0.5f;
    float ampSustain = 0.8f;
    float ampReleaseSec = 0.3f;
    float glideTimeSec = 0.08f;
    float volumeMult = 1.0f;

    // Runtime state
    Envelope ampEnv;
    Envelope filterEnv;
    bool hasPlayedAnyNote = false;
    float currentNote = 60.0f;
    float targetNote = 60.0f;
    float velocityGain = 1.0f;
    float targetVelocity = 1.0f;
    float smoothVolume = 1.0f;
    float targetLpG = 0.0356f;
    float targetNotchCycles = 220.0f / kSampleRate;
    float smoothLpG = 0.0356f;
    float smoothNotchCycles = 220.0f / kSampleRate;
    float smoothLpDamping = 1.4142f;
    float smoothNotchWidth = 1.0f;
    float smoothNotchDepth = 1.0f;

    float phase0 = 0.0f;
    float phase1 = 0.33f;
    float phase2 = 0.67f;
    float subPhase = 0.0f;
    float lfoPhase = 0.0f;

    Svf2 filter1;
    Svf2 filter2;
    Notch2 notch;
    Svf2 xover1;
    Svf2 xover2;
    float prevPre = 0.0f;
    float toneState = 0.0f;
    float hpL = 0.0f;
    float hpR = 0.0f;
    std::array<float, kWidthBufSize> widthBuf{};
    int widthPos = 0;
};

} // namespace polysynth

PSYN_REGISTER_CPP_VOICE(polysynth::ReeseSynthVoice)

#ifdef REESE_SELF_TEST
int main() { return polysynth::ReeseSynthVoice::selfTest(); }
#endif
