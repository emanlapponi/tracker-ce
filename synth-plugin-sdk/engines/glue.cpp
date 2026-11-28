// Port of Airwindows ButterComp2 (Copyright (c) 2016 airwindows), converted to float.
// MIT license: synth-plugin-sdk/LICENSE-AIRWINDOWS.txt.
#include "bus_common.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace polysynth
{

namespace
{

enum class GlueParamId : int
{
    BUS_MIXER_PARAM_IDS,
    kCompress,
    kOutput,
    kDryWet,
};

// Keeps 1 / target^2 finite when a hot negative signal drags a target towards zero.
constexpr float kMinTarget = 1e-6f;

} // namespace

/**
 * Glue compressor: two interleaved (flip) control sets per channel follow how far the signal sits
 * from the clip points, so gain reduction reacts to level without threshold or ratio controls.
 */
class GlueVoice : public bus::BusVoice<GlueVoice, GlueParamId>
{
  public:
    void process(const Context& /*ctx*/,
                 std::optional<AudioBufferStereoRef> inputBuffer,
                 AudioBufferStereoRef outputBuffer)
    {
        for (size_t i = 0; i < kAudioBufferSize; ++i)
        {
            outputBuffer[0][i] = compress(channels[0], bus::sampleAt(inputBuffer, 0, i));
            outputBuffer[1][i] = compress(channels[1], bus::sampleAt(inputBuffer, 1, i));
            flip = !flip;
        }
        bus::flushOutput(outputBuffer);
    }

    static void createMetadata(const Patch& /*patch*/, Patch::Metadata& metadata)
    {
        using namespace polysynth::sdk;

        auto helper = beginMetadata(metadata);
        bus::addMixerParams(helper);

        helper.addParam(
          *GlueParamId::kCompress,
          {
            .displayName = "Compress",
            .defaultValue = 30.0f,
            .minValue = 0.0f,
            .maxValue = 100.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:.0f}%", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          {
              // The input is driven up to +14 dB into the compressor and partly taken back out.
              const float amount = *val * 0.01f;
              voice.inputGain = dbToAmplitude(amount * 14.0f);
              voice.compFactor = 0.012f * (amount / 135.0f);
              voice.outputGain = 1.0f + (voice.inputGain - 1.0f) / 1.5f;
          });

        helper.addParam(
          *GlueParamId::kOutput,
          {
            .displayName = "Output",
            .defaultValue = 0.0f,
            .minValue = -12.0f,
            .maxValue = 6.0f,
            .valueFormatter =
              [](const Patch& /*patch*/, Patch::paramvalue_t value)
            { return fmt::format("{:+.1f} dB", value); },
          },
          [](auto& voice, Patch::optional_paramvalue_t val)
          { voice.outputAmp = dbToAmplitude(*val); });

        bus::addDryWetParam(helper, *GlueParamId::kDryWet);

        finishMetadata(
          metadata,
          {
            bus::makeMixerSection(),
            bus::makeFXSection("FX", { *GlueParamId::kCompress, *GlueParamId::kOutput, *GlueParamId::kDryWet }),
          });
    }

  private:
    // Index 0 follows the positive half of the signal, index 1 the negative half.
    struct Channel
    {
        std::array<float, 2> controlA = { 1.0f, 1.0f };
        std::array<float, 2> controlB = { 1.0f, 1.0f };
        std::array<float, 2> target = { 1.0f, 1.0f };
        float lastOutput = 0.0f;
    };

    // Written as state += (goal - state) * rate: the original state * (1 - rate) + goal * rate
    // loses precision in float at the very small rates used here.
    float compress(Channel& channel, float dry)
    {
        const float in = dry * inputGain;

        // Recovery slows down while the output is loud
        const float rate = compFactor / (1.0f + std::fabs(channel.lastOutput));

        std::array<float, 2> calc;
        std::array<float, 2> weight;
        for (int side = 0; side < 2; ++side)
        {
            const float shifted = std::max((side == 0 ? in : -in) + 1.0f, 0.0f);
            weight[side] = std::min(shifted * 0.5f, 1.0f);
            channel.target[side] = std::max(
              channel.target[side] + (shifted * shifted - channel.target[side]) * rate, kMinTarget);
            const float inverse = 1.0f / channel.target[side];
            calc[side] = inverse * inverse;
        }

        auto& control = flip ? channel.controlA : channel.controlB;
        const int active = in > 0.0f ? 0 : 1;
        control[active] += (calc[active] - control[active]) * rate;

        const float multiplier = control[0] * weight[0] + control[1] * weight[1];
        float out = in * multiplier / outputGain * outputAmp;
        out = out * wet + dry * (1.0f - wet);
        channel.lastOutput = out;
        return out;
    }

    std::array<Channel, 2> channels;
    bool flip = false;

    float inputGain = 1.0f;
    float compFactor = 0.0f;
    float outputGain = 1.0f;
    float outputAmp = 1.0f;
  public:
    float wet = 1.0f; // public: written by bus::addDryWetParam's stateless handler
};

} // namespace polysynth

PSYN_REGISTER_CPP_VOICE(polysynth::GlueVoice)
