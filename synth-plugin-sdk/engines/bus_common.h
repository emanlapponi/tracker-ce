#pragma once

#include "psyn/psyn_cpp_bridge.h"
#include "PolySynth/sdk/SynthVoiceSDK.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace polysynth::bus
{

static constexpr int kTrackSources = 8;
static constexpr int kSynthSources = 3;
static constexpr int kMixerParamCount = kTrackSources + kSynthSources;
static_assert(kTrackSources == Patch::Metadata::Param::kInputSourceSynthBase);

// Mixer params come first in every bus engine, so a mixer param id equals its input source id.
// Engines continue their own enum after kSynth3.
#define BUS_MIXER_PARAM_IDS                                                                        \
    kTrack1 = 0, kTrack2, kTrack3, kTrack4, kTrack5, kTrack6, kTrack7, kTrack8, kSynth1, kSynth2,  \
      kSynth3

inline std::string formatOnOff(const Patch& /*patch*/, Patch::paramvalue_t value)
{
    return value > 0.5f ? "On" : "Off";
}

// Bit-check avoids -ffast-math (-ffinite-math-only) folding std::isnan/std::isfinite away.
inline float finiteOrZero(float s)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &s, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u ? s : 0.0f;
}

inline float sampleAt(const std::optional<AudioBufferStereoRef>& buffer, size_t channel, size_t i)
{
    return buffer ? finiteOrZero((*buffer)[channel][i]) : 0.0f;
}

// Flush denormals and NaN/Inf to zero. ARM Cortex-M7 doesn't handle denormals efficiently, and
// NaN propagation causes silent track dropout.
inline void flushOutput(AudioBufferStereoRef output)
{
    for (size_t i = 0; i < output[0].size(); ++i)
    {
        for (int ch = 0; ch < 2; ++ch)
        {
            float& sample = output[ch][i];
            sample = finiteOrZero(sample);
            if (std::fabs(sample) < 1e-20f)
            {
                sample = 0.0f;
            }
        }
    }
}

template<class Voice>
void addSourceParam(sdk::ParamHelper<Voice>& helper,
                    int paramId,
                    std::string name,
                    int inputSource,
                    bool isSidechain)
{
    helper.addParam(
      paramId,
      {
        .displayName = std::move(name),
        .defaultValue = 0,
        .minValue = 0,
        .maxValue = 1,
        .isEnum = true,
        .valueFormatter = formatOnOff,
        .inputSource = inputSource,
        .inputSidechain = isSidechain,
      },
      [](auto& /*voice*/, Patch::optional_paramvalue_t /*val*/) {});
}

template<class Voice>
void addMixerParams(sdk::ParamHelper<Voice>& helper)
{
    for (int i = 0; i < kTrackSources; ++i)
    {
        addSourceParam(helper, i, fmt::format("Track {}", i + 1), i, false);
    }
    for (int i = 0; i < kSynthSources; ++i)
    {
        addSourceParam(helper,
                       kTrackSources + i,
                       fmt::format("Synth {}", i + 1),
                       Patch::Metadata::Param::kInputSourceSynthBase + i,
                       false);
    }
}

inline sdk::EditorSection makeMixerSection()
{
    sdk::EditorSection mixer{ .name = "Mixer", .shortName = "Mixer" };
    for (int i = 0; i < kMixerParamCount; ++i)
    {
        mixer.elements.push_back({ .type = sdk::EditorElement::Type::kParam, .id = i });
    }
    return mixer;
}

template<class Voice>
void addDryWetParam(sdk::ParamHelper<Voice>& helper, int paramId, float defaultValue = 100.0f)
{
    helper.addParam(
      paramId,
      {
        .displayName = "Dry/Wet",
        .defaultValue = defaultValue,
        .minValue = 0.0f,
        .maxValue = 100.0f,
        .valueFormatter =
          [](const Patch& /*patch*/, Patch::paramvalue_t value)
        { return fmt::format("{:.0f}%", value); },
      },
      [](auto& voice, Patch::optional_paramvalue_t val) { voice.wet = *val * 0.01f; });
}

inline sdk::EditorSection makeFXSection(std::string name, std::vector<int> paramIds)
{
    sdk::EditorSection fx{ .name = std::move(name), .shortName = "FX" };
    for (int id : paramIds)
    {
        fx.elements.push_back({ .type = sdk::EditorElement::Type::kParam, .id = id });
    }
    return fx;
}

/**
 * Base for insert effect engines that process the routed bus input. Derived classes implement
 * process(ctx, input, output) and a static createMetadata(). The input is empty when nothing is
 * routed.
 */
template<class Derived, class ParamIdEnum>
class BusVoice : public sdk::CustomSynthVoice<Derived, ParamIdEnum>
{
  public:
    using Context = InstrumentVoice::InstrumentVoiceContext;

    // Input-driven activity. Must NOT build with --supports-idle-sleep: the host sleep path
    // skips renderVoiceAudio entirely, hasInput would never update, and the bus could not wake.
    bool isActive() final { return hasInput; }

    void onNoteOn(const Context& /*ctx*/, note_t /*note*/, float /*velocity*/, bool /*legato*/) final
    {
    }

    void onNoteOff(const Context& /*ctx*/, note_t /*note*/) final {}

    void renderVoiceAudio(const Context& ctx, AudioBufferStereoRef outputBuffer)
    {
        renderVoiceAudio(ctx, std::nullopt, outputBuffer, {});
    }

    void renderVoiceAudio(const Context& ctx,
                          std::optional<AudioBufferStereoRef> inputBuffer,
                          AudioBufferStereoRef outputBuffer,
                          std::span<AudioBufferRef> /*auxOutBuffer*/)
    {
        // Presence-based, not level-based: skipping process() on quiet input would freeze
        // engine state (e.g. SIDECHAIN's release envelope) and duck resumed audio.
        hasInput = inputBuffer.has_value() || ctx.sidechainBuffer.has_value();
        if (!hasInput)
        {
            // No input routed; output silence
            for (size_t i = 0; i < outputBuffer[0].size(); ++i)
            {
                outputBuffer[0][i] = 0.0f;
                outputBuffer[1][i] = 0.0f;
            }
            return;
        }
        static_cast<Derived*>(this)->process(ctx, inputBuffer, outputBuffer);
    }

  protected:
    static sdk::ParamHelper<Derived> beginMetadata(Patch::Metadata& metadata)
    {
        using Base = sdk::CustomSynthVoice<Derived, ParamIdEnum>;
        constexpr size_t kParamCount = enumutil::EnumMax<ParamIdEnum>::value + 1;

        metadata.params.resize(kParamCount);
        metadata.params.shrink_to_fit();
        if (Base::paramHandlers.empty())
        {
            Base::paramHandlers.resize(kParamCount);
        }
        return sdk::ParamHelper<Derived>(metadata, Base::paramHandlers);
    }

    static void finishMetadata(Patch::Metadata& metadata, std::vector<sdk::EditorSection> sections)
    {
        metadata.layoutFlat = Patch::Metadata::EditorLayout{ .sections = std::move(sections) };
        metadata.layout23 = metadata.layoutFlat;
        metadata.outputChannels = Patch::Metadata::OutputChannels::kStereo;
        metadata.maxVoices = 1;
    }

  private:
    bool hasInput = false;
};

} // namespace polysynth::bus
