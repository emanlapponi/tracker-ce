# Spec: Reese `.psyn` Synth Engine

## Objective

Add a minimal, IMX-only `.psyn` engine that recreates a recognizable Reese bass on Tracker+ and Tracker Mini. The first playable version must preserve the sound’s defining behavior—free-running detuned saw phase beating, legato glide, filtered growl, post-filter distortion, and a mono sub—while staying well inside the Cortex-M7 real-time and SDRAM budgets.

## ASSUMPTIONS

1. The engine is a new open-source reference under `synth-plugin-sdk/engines/`, not a change to the firmware synth host.
2. The starting identity is `REES` / `Reese Bass`; this can be changed before implementation.
3. The first version prioritizes the core Reese character over exhaustive control count. Advanced chorus, formant movement, multiband distortion, randomization, and sample slots are deliberately omitted.
4. One engine instance is intended to be monophonic. The host still exposes its normal voice allocation, but overlapping notes are handled as legato rather than creating a supersaw chord stack.

## Tech Stack

- C++20, using `polysynth::sdk::CustomSynthVoice` and `psyn/psyn_cpp_bridge.h`.
- Existing ARM GCC 10.3 Cortex-M7 toolchain and `psyn_builder.py`.
- Existing SDK helpers `fastSine`, `fastPow2`, `noteToFreq`, and `detuneMult`.
- No new dependencies, firmware ABI changes, sample slots, or host-side files.

## Commands

```bash
# Build the reference engines, including the new REESE.psyn target
make -C synth-plugin-sdk

# Package a rebuilt ELF manually when iterating
python3 synth-plugin-sdk/tools/psyn_builder.py \
  --elf synth-plugin-sdk/build/REESE.elf \
  --out synth-plugin-sdk/build/REESE.psyn \
  --code-name REESE \
  --display-name "Reese Bass" \
  --patch-folder REESE \
  --type-id-wave 0 \
  --type-id-play-tracker 0 \
  --default-voices 1 \
  --max-voices 8 \
  --output-channels 2 \
  --renders-aux 0 \
  --has-sample-slots 0 \
  --supports-idle-sleep 1 \
  --has-voice-tick-idle 1 \
  --has-randomize-patch 0

# Run the repository’s existing plugin build checks
make -C synth-plugin-sdk clean
make -C synth-plugin-sdk
```

The repository has no SDK unit-test harness. Verification is therefore split between a host-side DSP self-check and on-device behavior checks described below.

## Project Structure

```text
synth-plugin-sdk/
├── engines/
│   └── reese.cpp       # New Reese voice, metadata, DSP, and registration
├── examples/
│   └── reese_check.cpp # Small host-side render/parameter self-check
└── Makefile             # Add REESE ELF and .psyn build/package targets
```

No firmware or documentation change is required for the first implementation. If the engine name, control names, or installation instructions later change, update the existing SDK docs in the same change.

## Code Style

Follow `chip.cpp`: a compact parameter enum, SDK helpers, per-block coefficient hoisting, and one `createMetadata` implementation that supplies `layoutFlat`, `layout23`, `layout33`, and default macros.

```cpp
enum class ReeseParamId : int
{
    kDetuneA = 0,
    kDetuneB,
    kDetuneC,
    kSubLevel,
    kCutoff,
    kResonance,
    kFilterKeyTrack,
    kFilterEnvAmount,
    kFilterAttack,
    kFilterDecay,
    kFilterSustain,
    kLfoRate,
    kLfoCutoffDepth,
    kDrive,
    kDistTone,
    kDistDryWet,
    kCrossover,
    kWiden,
    kAmpAttack,
    kAmpRelease,
    kGlideTime,
    kVolume,
};
```

Use `float` throughout, explicit `.0f` constants, stateless parameter lambdas, and no exception/RTTI-dependent constructs. Keep comments limited to non-obvious DSP decisions such as phase continuity and crossover behavior.

## Reese Implementation

### Voice model

- Use a `CustomSynthVoice<ReeseSynthVoice, ReeseParamId>` voice with a default monophonic/legato behavior.
- Keep one continuously running three-saw oscillator bank (Left, Center, Right) and one sine sub. Oscillator phase is not reset on note-on, including after release.
- Left and Right are panned hard left/right; Center is center-panned and not detunable (Center Vol only). Left and Right share a symmetric detune knob (unison at 0, ±12 cents at 0.6, ±33 cents at 1 — a quadratic curve that spreads harder as the knob climbs) and a shared Sides Vol.
- Glide the active pitch over `0–300 ms`; use the requested glide time for legato transitions.
- Detune oscillators in cents so their relative beat rate remains pitch-dependent.
- Apply a simple amp envelope with `1–5 ms` attack and `10–80 ms` release; this only gates amplitude and must not reset oscillator phase.

### Oscillators and filter

- Generate three band-limited saws with PolyBLEP or an equally simple band-limiting technique already suitable for the M7 FPU.
- Use a smooth 2-stage state-variable lowpass for the rolloff, followed by a lowpass-feedback comb filter (Freeverb-style) for the honk: a delay line with a unity-gain one-pole lowpass in the feedback path. The comb delay rings at the cutoff frequency, so the honk peak sits at the cutoff knob position (`40 Hz–10 kHz`); resonance drives the feedback coefficient (honk amount) and the damping coefficient rolls the resonance off with frequency. Key tracking and a bipolar filter-envelope amount still drive the cutoff.
- Implement a separate filter ADSR with attack, decay, and sustain; its output modulates the LP cutoff before the waveshaper.
- Use one tempo-synced triangle LFO for optional cutoff modulation. Compute its rate from `InstrumentVoiceContext::tempo`.

### Distortion and stereo management

- Place the soft-clip/tanh waveshaper after the filter, with drive, tone, and dry/wet controls.
- Use a fixed `2×` oversampling path for the first version to reduce obvious aliasing without an exposed oversampling control.
- Use a Linkwitz-Riley four-pole crossover near the requested `80–200 Hz` range. Sum the low band to mono; apply a cheap fixed stereo/ensemble widening only above the crossover.
- Add a fixed output high-pass around `25–30 Hz` and a conservative soft limiter before the final gain.

### Default patch and UI

The default patch should use the supplied starting point: Left/Right spread ±12 cents, Center unison, one-octave-down sine sub at about `70%`, `500 Hz` LP cutoff, `40%` resonance, `50%` key tracking, filter-envelope attack `0`, decay about `300 ms`, sustain `0%` (the envelope sweeps the comb spacing up at note-on, then decays back to the knob position), amount `+30%`, quarter-note triangle LFO at `10–20%` cutoff depth, `80 ms` legato glide, `9 dB` drive, `120 Hz` crossover, and widening on the high band.

Use no more than six flat editor sections so the Tracker patch editor remains legible:

1. **Oscillator** — center vol, sides vol, detune, sub level, sub octave
2. **Filter** — LP cutoff, resonance, key track
3. **Filter Env** — attack, decay, sustain, amount
4. **LFO** — rate, sync, shape, depth
5. **Shaper** — drive, tone, dry/wet, crossover, widening
6. **Voice** — amp attack/decay/sustain/release, play mode, glide, volume

Expose MIDI CC mappings only where the SDK has a suitable existing CC; otherwise leave them absent rather than inventing misleading mappings.

## Performance and Memory Budget

- Render in the existing `128`-sample blocks at `44.1 kHz`; hoist frequency, filter, envelope, LFO, and gain coefficients outside the sample loop where possible.
- Do not allocate heap, open files, use `double`, or perform SD I/O in any real-time callback.
- Avoid sample slots and dynamic voice expansion. The default voice count is one; max remains the host-supported eight for compatibility.
- Keep per-voice state small (phases, envelopes, filter/crossover/waveshaper history, pitch state). Target an ELF footprint below the reference OXIDE engine and comfortably below the `1920 KB` arena.
- Provide `isActive()`, `tickIdle()`, idle-sleep support, and accurate voice state so an idle engine consumes no unnecessary audio CPU.

## Testing Strategy

### Host-side DSP self-check

Add `synth-plugin-sdk/examples/reese_check.cpp`, a small non-plugin harness compiled by the existing host toolchain. It should exercise pure DSP/state behavior without the `.psyn` ABI and assert:

- Phase advances at the intended frequency and is not reset by repeated note events.
- Detune produces the expected pitch relationship rather than merely changing amplitude.
- Filter and distortion remain finite and bounded at minimum, default, and extreme parameters.
- Low-band output remains centered in a mono sum and the output high-pass removes DC.
- Parameter changes do not produce NaN/Inf or unbounded filter state.

The exact executable target will follow the repository’s existing build conventions; if no host test target exists, make the check a separate explicit `make reese-check` target rather than adding a test framework.

### Hardware acceptance

- `REESE.psyn` appears as **Reese Bass** in the Tracker+ and Tracker Mini synth model selectors after copying it to `/System/Synths/`.
- A sustained E1 glides to E2 with audible, continuously evolving phase beating; the beat rate rises with pitch.
- The sub remains centered and does not disappear when the output is summed to mono.
- Filter envelope and LFO produce the expected cutoff movement; drive remains post-filter.
- High notes with distortion do not produce obvious inharmonic hash or whistling.
- The engine loads with the other reference engines and does not evict or destabilize the existing synth pool.

## Boundaries

- **Always:** preserve SDK callback rules, use `float`, keep real-time work bounded, and verify the plugin build before reporting completion.
- **Ask first:** changing the engine name or adding sample slots, randomization, multiband distortion, additional LFOs, or host/firmware changes.
- **Never:** add dependencies, edit generated linker memory maps, perform SD I/O during audio rendering, use `double`, or introduce hidden firmware ABI changes for this engine.

## Success Criteria

1. `make -C synth-plugin-sdk` builds `synth-plugin-sdk/build/REESE.psyn` without warnings or errors.
2. The host-side DSP self-check passes for default and extreme parameter combinations.
3. The generated engine exposes the six specified editor sections and the default Reese patch values.
4. On Tracker+ and Tracker Mini, the engine is detected, plays monophonically with legato glide, and passes the hardware checks above.
5. Idle behavior reports `isActive() == false` after the release tail and supports `tickIdle()` phase continuity.

## Open Questions

- Confirm the display/code name `Reese Bass` / `REES` is acceptable.
- Confirm that omitting randomization and sample slots from the first version is acceptable.
- Confirm whether a fixed `2×` oversampler is sufficient for the first playable release; this is the main aliasing/performance tradeoff.