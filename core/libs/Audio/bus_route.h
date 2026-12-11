#pragma once

#include <array>
#include <cstdint>

// Pure bit rules for bus insert routing, shared by the audio thread (PolySynth) and the
// host-side self-check (bus_route_check.cpp, `make route-test`).
namespace bus_route
{

constexpr int kTrackSources = 8;
constexpr int kSynthSourceBase = kTrackSources; // == Patch::Metadata::Param::kInputSourceSynthBase

enum Channel
{
    kBusInput = 0,
    kBusSidechain,
    kBusChannelCount
};

struct Route
{
    bool isBus = false;
    std::array<uint16_t, kBusChannelCount> sources = {};
};

// inputSource follows Patch::Metadata::Param::inputSource (-1 = not a routing source);
// enabled is the final param value (macros included) > 0.5. A part may only take tracks and
// earlier parts: a part renders before any part that can consume it, so chains cannot cycle.
inline void addSource(Route& route, int partIdx, int inputSource, bool inputSidechain, bool enabled)
{
    route.isBus = true;
    const bool isAvailable = inputSource < kSynthSourceBase ||
                             inputSource - kSynthSourceBase < partIdx;
    if (isAvailable && enabled)
    {
        route.sources[inputSidechain ? kBusSidechain : kBusInput] |= 1u << inputSource;
    }
}

inline float gainStep(float previous, float target, int sampleCount)
{
    return (target - previous) / sampleCount;
}

} // namespace bus_route
