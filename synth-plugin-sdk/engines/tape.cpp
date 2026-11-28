// Port of Airwindows TapeHack3 (Copyright (c) airwindows), converted to float.
// MIT license: synth-plugin-sdk/LICENSE-AIRWINDOWS.txt.
// Fixed to 44.1 kHz, so the sample rate scaling of the original is gone.
#include "bus_common.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace polysynth
{

namespace
{

enum class TapeParamId : int
{
    BUS_MIXER_PARAM_IDS,
    kInput,
    kOutput,
    kSmooth,
    kDryWet,
};

// The saturation curve peaks here, the input is clipped to it before the series
constexpr float kClip = 2.305929007734908f;

} // namespace

/**
 * Tape saturation: a truncated series approximating sin() shapes the signal, then the gain is
 * modulated by the higher derivatives of what the shaping removed, which tames aliasing.
 */
class TapeVoice : public bus::BusVoice<TapeVoice, TapeParamId>
{
  public:
    TapeVoice()
    {
        controls[kInputControl].target = 1.0f;
        controls[kOutputControl].target = kOutputUnity;
        controls[kWetControl].target = 1.0f;
        setSmoothing(50.0f);
    }

    void process(const Context& /*ctx*/,
                 std::optional<AudioBufferStereoRef> inputBuffer,
                 AudioBufferStereoRef outputBuffer)
    {
        for (size_t i = 0; i < kAudioBufferSize; ++i)
        {
            advanceControls();
            outputBuffer[0][i] = saturate(channels[0], bus::sampleAt(inputBuffer, 0, i));
            outputBuffer[1][i] = saturate(channels[1], bus::sampleAt(inputBuffer, 1, i));
        }
        bus::flushOutput(outputBuffer);
    }

    static void createMetadata(const Patch& /*patch*/, Patch::Metadata& metadata)
    {
        using namespace polysynth::sdk;

        auto helper = beginMetadata(metadata);
        bus::addMixerParams(helper);

        helper.addParam(
          *TapeParamId::kInput,
          {
            .displayName = "Input",
            .defaultValue = 0.0f,
            .minValue = -24.0f,
            .maxValue = 20.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:+.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.controls[kInputControl].target = dbToAmplitude(*val); });

        helper.addParam(
          *TapeParamId::kOutput,
          {
            .displayName = "Output",
            .defaultValue = 0.0f,
            .minValue = -24.0f,
            .maxValue = 0.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:+.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.controls[kOutputControl].target = kOutputUnity * dbToAmplitude(*val); });

        helper.addParam(
          *TapeParamId::kSmooth,
          {
            .displayName = "Smooth",
            .defaultValue = 50.0f,
            .minValue = 0.0f,
            .maxValue = 100.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f}%", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val) { voice.setSmoothing(*val); });

        helper.addParam(
          *TapeParamId::kDryWet,
          {
            .displayName = "Dry/Wet",
            .defaultValue = 100.0f,
            .minValue = 0.0f,
            .maxValue = 100.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f}%", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.controls[kWetControl].target = *val * 0.01f; });

        finishMetadata(
          metadata,
          {
            bus::makeMixerSection(),
            bus::makeFXSection("FX",
                               { *TapeParamId::kInput,
                                 *TapeParamId::kOutput,
                                 *TapeParamId::kSmooth,
                                 *TapeParamId::kDryWet }),
          });
    }

  private:
    static constexpr float kOutputUnity = 0.9239f;

    enum ControlId
    {
        kInputControl,
        kOutputControl,
        kWetControl,
        kControlCount,
    };

    // The target is latched once per smoothing cycle and a quadratic Bezier through the last
    // three latched values keeps parameter changes free of zipper noise.
    struct Control
    {
        float target = 0.0f;
        float a = 0.0f;
        float b = 0.0f;
        float c = 0.0f;
        float value = 0.0f;
    };

    struct Channel
    {
        std::array<float, 4> previous{};
    };

    void setSmoothing(float percent)
    {
        const float rate = (1.0f - percent * 0.01f) * 0.25f;
        const float cycle = std::max(rate * rate * rate, 0.00001f);
        const int steps = static_cast<int>(1.0f / cycle);
        cycleStep = 0.99999999f / steps;
        cycleEnd = 1.0f - cycleStep * (static_cast<float>(steps) / (steps + 1.0f));
    }

    void advanceControls()
    {
        cycle += cycleStep;
        if (cycle > cycleEnd)
        {
            cycle = 0.0f;
            for (auto& control : controls)
            {
                control.c = control.b;
                control.b = control.a;
                control.a = control.target;
            }
        }

        const float t = cycle;
        const float s = 1.0f - t;
        for (auto& control : controls)
        {
            control.value =
              (control.b + control.c * s * s + control.b * 2.0f * s * t + control.a * t * t) * 0.5f;
        }
    }

    float saturate(Channel& channel, float dry)
    {
        const float raw = dry * controls[kInputControl].value;
        const float x = std::clamp(raw, -kClip, kClip);
        const float x2 = x * x;

        float power = x * x2;
        float y = x - power / 6.0f;
        power *= x2;
        y += power / 69.0f;
        power *= x2;
        y -= power / 2530.08f;
        power *= x2;
        y += power / 224985.6f;
        power *= x2;
        y -= power / 9979200.0f;

        // Successive differences of the removed part: position, velocity, acceleration, jerk, snap
        const float position = raw - y;
        const float velocity = channel.previous[0] - position;
        channel.previous[0] = position;
        const float acceleration = channel.previous[1] - velocity;
        channel.previous[1] = velocity;
        const float jerk = channel.previous[2] - acceleration;
        channel.previous[2] = acceleration;
        const float snap = channel.previous[3] - jerk;
        channel.previous[3] = jerk;

        y *= 1.0f + std::fabs(acceleration) * 0.0618f - std::fabs(jerk) * 0.05982f +
             std::fabs(snap) * 0.0206f;

        const float wet = controls[kWetControl].value;
        return y * controls[kOutputControl].value * wet + dry * (1.0f - wet);
    }

    std::array<Control, kControlCount> controls;
    std::array<Channel, 2> channels;
    float cycle = 0.0f;
    float cycleStep = 0.0f;
    float cycleEnd = 1.0f;
};

} // namespace polysynth

PSYN_REGISTER_CPP_VOICE(polysynth::TapeVoice)
