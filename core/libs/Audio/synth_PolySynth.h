#pragma once

#include "AudioStream.h"
#include "amplifier.h"
#include "bus_route.h"
#include <array>
#include <atomic>

class Synth;

class PolySynth : public AudioStream
{
  public:
    static constexpr int kTrackInputs = 8;

    PolySynth(void)
      : AudioStream(2 * kTrackInputs, inputQueue)
    {
    }

    using PanningAmplifiers = AudioAmplifier[kSynthParts][2]; // [part][left, right]

    void init(Synth* trackerSynth, const PanningAmplifiers* panningAmplifiers);
    void setGain(int idx, float gainDB);
    virtual void update(void) override;
    // Bits 0..7: sample tracks, 8..10: synth parts (Param::inputSource numbering).
    // Recomputed from live params on purpose: audioEngine::update() calls this before
    // update_all() so the direct-mix mute lands in the same block as the bus sum.
    uint16_t computeRoutedSources() const;
    bool canRenderParts() const
    {
        return !isBlocked &&
               (AudioStream::renderMode ||
                overloadCooldownBlocks.load(std::memory_order_relaxed) == 0);
    }

    static constexpr int kSend1Offset = 2 * kSynthParts;
    static constexpr int kSend2Offset = 3 * kSynthParts;
    static constexpr int kRightChannelOffset = kSynthParts;

  private:
    using BusRoute = bus_route::Route;

    BusRoute getBusRoute(int partIdx) const;
    void renderParts(audio_block_t* const* trackBlocks);

    Synth* trackerSynth = nullptr;
    const PanningAmplifiers* panningAmplifiers = nullptr;
    bool isBlocked = true;
    float gainDB[kSynthParts] = {};
    std::atomic<uint8_t> overloadCooldownBlocks = 0;
    audio_block_t* inputQueue[2 * kTrackInputs];
};
