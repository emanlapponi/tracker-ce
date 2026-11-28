#include "bus_common.h"

#include <algorithm>
#include <cmath>

namespace polysynth
{

namespace
{

enum class SidechainParamId : int
{
    BUS_MIXER_PARAM_IDS,
    kIntensity,
    kAttack,
    kRelease,
    kCurve,
    kSidechainTrack1,
    kSidechainTrack2,
    kSidechainTrack3,
    kSidechainTrack4,
    kSidechainTrack5,
    kSidechainTrack6,
    kSidechainTrack7,
    kSidechainTrack8,
    kSidechainSynth1,
    kSidechainSynth2,
    kSidechainSynth3,
};

float msToCoeff(float ms)
{
    return 1.0f - std::exp(-2.2f * 1000.0f / (sdk::kSampleRate * ms));
}

} // namespace

/**
 * Sidechain ducking: follows the envelope of the sidechain input and reduces the main input
 * accordingly. Zero latency (no look-ahead delay), simpler than a full limiter.
 */
class SidechainVoice : public bus::BusVoice<SidechainVoice, SidechainParamId>
{
  public:
    void process(const Context& ctx,
                 std::optional<AudioBufferStereoRef> inputBuffer,
                 AudioBufferStereoRef outputBuffer)
    {
        for (size_t i = 0; i < kAudioBufferSize; ++i)
        {
            const std::array<float, 2> in = { bus::sampleAt(inputBuffer, 0, i),
                                              bus::sampleAt(inputBuffer, 1, i) };

            // Envelope follower on sidechain input
            const float sidechainPeak =
              ctx.sidechainBuffer ? std::fabs(bus::finiteOrZero((*ctx.sidechainBuffer)[i])) : 0.0f;
            const float coeff = (sidechainPeak > envelope) ? attackCoeff : releaseCoeff;
            envelope += coeff * (sidechainPeak - envelope);

            // Map envelope to gain reduction based on intensity and curve
            const float normalized = std::clamp(envelope * intensity, 0.0f, 1.0f);
            const float gain = (curve == kCurveLinear) ? (1.0f - normalized)
                                                       : sdk::fastPow2(-normalized * 3.0f * 1.44269504f);

            outputBuffer[0][i] = in[0] * gain;
            outputBuffer[1][i] = in[1] * gain;
        }
        bus::flushOutput(outputBuffer);
    }

    static void createMetadata(const Patch& /*patch*/, Patch::Metadata& metadata)
    {
        using namespace polysynth::sdk;

        auto helper = beginMetadata(metadata);
        bus::addMixerParams(helper);

        for (int i = 0; i < bus::kTrackSources; ++i)
        {
            bus::addSourceParam(helper,
                                *SidechainParamId::kSidechainTrack1 + i,
                                fmt::format("SC Track {}", i + 1),
                                i,
                                true);
        }
        for (int i = 0; i < bus::kSynthSources; ++i)
        {
            bus::addSourceParam(helper,
                                *SidechainParamId::kSidechainSynth1 + i,
                                fmt::format("SC Synth {}", i + 1),
                                Patch::Metadata::Param::kInputSourceSynthBase + i,
                                true);
        }

        helper.addParam(
          *SidechainParamId::kIntensity,
          {
            .displayName = "Intensity",
            .defaultValue = 50.0f,
            .minValue = 0.0f,
            .maxValue = 100.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f}%", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.intensity = *val * 0.01f; });

        helper.addParam(
          *SidechainParamId::kAttack,
          {
            .displayName = "Attack",
            .defaultValue = 5.0f,
            .minValue = 1.0f,
            .maxValue = 100.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f} ms", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.attackCoeff = msToCoeff(*val); });

        helper.addParam(
          *SidechainParamId::kRelease,
          {
            .displayName = "Release",
            .defaultValue = 100.0f,
            .minValue = 1.0f,
            .maxValue = 1000.0f,
            .editCurve = Patch::Metadata::Param::Curve::kExponential,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f} ms", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.releaseCoeff = msToCoeff(*val); });

        helper.addParam(
          *SidechainParamId::kCurve,
          {
            .displayName = "Curve",
            .defaultValue = 0,
            .minValue = 0,
            .maxValue = 1,
            .isEnum = true,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return value > 0.5f ? "Exp" : "Linear"; },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.curve = (*val > 0.5f) ? kCurveExponential : kCurveLinear; });

        EditorSection sidechain{ .name = "Sidechain", .shortName = "SC" };
        for (int i = 0; i < bus::kMixerParamCount; ++i)
        {
            sidechain.elements.push_back(
              { .type = EditorElement::Type::kParam, .id = *SidechainParamId::kSidechainTrack1 + i });
        }

        finishMetadata(
          metadata,
          {
            bus::makeMixerSection(),
            std::move(sidechain),
            bus::makeFXSection("FX", { *SidechainParamId::kIntensity, *SidechainParamId::kAttack,
                                       *SidechainParamId::kRelease, *SidechainParamId::kCurve }),
          });
    }

  private:
    static constexpr int kCurveLinear = 0;
    static constexpr int kCurveExponential = 1;

    float intensity = 0.5f;
    float attackCoeff = msToCoeff(5.0f);
    float releaseCoeff = msToCoeff(100.0f);
    int curve = kCurveLinear;

    float envelope = 0.0f;
};

} // namespace polysynth

PSYN_REGISTER_CPP_VOICE(polysynth::SidechainVoice)
