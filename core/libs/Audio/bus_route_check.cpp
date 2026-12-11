// Host-side self-check for bus_route.h: compile and run with `make route-test` (no firmware).
#include "bus_route.h"

#include <cassert>

using namespace bus_route;

int main()
{
    // An enabled track source lands in the main input mask (this mutes the track's direct channel).
    {
        Route r;
        addSource(r, 0, 3, false, true); // Track 4 into part 0
        assert(r.isBus);
        assert(r.sources[kBusInput] == (1u << 3));
        assert(r.sources[kBusSidechain] == 0);
    }

    // A sidechain-only source must NOT land in the main mask (direct channel stays live).
    {
        Route r;
        addSource(r, 0, 5, true, true);
        assert(r.isBus);
        assert(r.sources[kBusInput] == 0);
        assert(r.sources[kBusSidechain] == (1u << 5));
    }

    // Part 2 takes earlier synth parts (0, 1) but not itself.
    {
        Route r;
        addSource(r, 2, kSynthSourceBase + 0, false, true);
        addSource(r, 2, kSynthSourceBase + 1, false, true);
        addSource(r, 2, kSynthSourceBase + 2, false, true);
        assert(r.isBus);
        assert(r.sources[kBusInput] == ((1u << kSynthSourceBase) | (1u << (kSynthSourceBase + 1))));
    }

    // Part 0 takes no synth source at all (none render before it).
    {
        Route r;
        addSource(r, 0, kSynthSourceBase + 0, false, true);
        assert(r.isBus);
        assert(r.sources[kBusInput] == 0);
    }

    // A disabled source param still marks the engine as a bus but routes nothing.
    {
        Route r;
        addSource(r, 1, 0, false, false);
        assert(r.isBus);
        assert(r.sources[kBusInput] == 0);
    }

    // Full mask: all 8 tracks + both available synth parts into part 2 = bits 0..9
    // (bit 10 would be part 2's own output, which it cannot take).
    {
        Route r;
        for (int track = 0; track < kTrackSources; track++)
        {
            addSource(r, 2, track, false, true);
        }
        addSource(r, 2, kSynthSourceBase, false, true);
        addSource(r, 2, kSynthSourceBase + 1, false, true);
        addSource(r, 2, kSynthSourceBase + 2, false, true); // rejected
        assert(r.sources[kBusInput] == (1u << 10) - 1);
        assert(r.sources[kBusSidechain] == 0);
    }

    // A block ramp starts at the old gain and approaches (but does not reach) the target.
    {
        constexpr int sampleCount = 128;
        const float step = gainStep(0.0f, 1.0f, sampleCount);
        assert(0.0f + step * 0 == 0.0f);
        assert(0.0f + step * (sampleCount - 1) > 0.99f);
        assert(0.0f + step * (sampleCount - 1) < 1.0f);
        assert(1.0f + gainStep(1.0f, 1.0f, sampleCount) * (sampleCount - 1) == 1.0f);
    }

    return 0;
}
