# DoubleTracker

An LV2 guitar double-tracking plugin written in [Faust](https://faust.grame.fr/). Simulates the sound of two separate guitar takes panned hard left/right, without requiring the guitarist to actually play the part twice.

## How It Works

The plugin takes a mono guitar input and produces stereo output: the dry signal on the left channel and an algorithmically "doubled" copy on the right.

The wet path applies several layers of processing to differentiate it from the dry signal:

1. **Micro-delay** - A slowly wandering delay (5-60 ms depending on Timing) built from quasi-random sinusoidal wander plus a slow drift component. Simulates natural timing variation between two performances.
2. **Allpass phase shifting** - 8 cascaded first-order allpass filters with LFO-modulated coefficients. The Push control scales both the modulation depth and speed, creating timbral/phase differences between the channels.
3. **Pitch modulation** - A modulated delay line centered at 5 ms, driven by three slow, non-harmonically related oscillators (0.04-0.11 Hz), adds quasi-random pitch drift. The Drift control sets the overall depth. Drift is gentler right after a detected onset and doubles over the next 0.5 s of sustain (up to ±20 ms of delay excursion at the default Drift, ±40 ms at maximum; delays below the resampler's 16-sample minimum are clamped). The onset only changes how fast the pitch drifts, never the delay position itself, so note attacks don't cause pitch glides that would sound like chorus when the stereo output is summed to mono.
4. **Spectral tilt** - A slowly wandering high-shelf filter (±1.1 dB at 1 kHz) provides time-varying tonal variation.
5. **Asymmetric saturation** - Soft clipping with 2nd and 3rd harmonic generation adds timbral coloring that differs from the dry signal.
6. **Transient softener** - Reduces fast attack transients by up to 25%, simulating pick angle and pressure variation between takes.

The wet channel has a fixed +1.5 dB gain bias to keep it consistently present in the mix.

Both delay lines (micro-delay and pitch modulation) move continuously, so they read between samples through a band-limited resampler (`dsp/sincdelay.lib`): a 32-tap Kaiser-windowed sinc, flat to about 0.42 × the sample rate (18.4 kHz at 44.1 kHz) with interpolation images about 80 dB down. Linear interpolation would dull the top octave by an amount that varies with the delay, and as the delay moves its images would fold back as inharmonic grit around high notes. The resampler needs 16 samples on either side of the read point, so the shortest possible delay is 16 samples (0.36 ms at 44.1 kHz) rather than 0.

## Parameters

| Parameter | Range | Default | Description |
|---|---|---|---|
| **Timing** | 0.0 - 1.0 | 0.5 | Controls the range of micro-delays (5-60 ms). Low values give tight doubling, high values give a looser feel. |
| **Push** | 0.0 - 1.0 | 0.5 | Controls allpass phase-shifting depth and LFO speed (1×-6×). At 0 the wet signal has no phase modulation. At 1.0 there is noticeable tonal movement. |
| **Drift** | 0.0 - 1.0 | 0.5 | Pitch drift depth. 0 turns pitch modulation off, 0.5 gives about 5.6 cents RMS (13 cents peak), 1.0 doubles it. |
| **Sensitivity** | 0.0 - 1.0 | 0.5 | Onset detection threshold on a dB scale: 0 dBFS at 0.0 down to -60 dBFS at 1.0 (6 dB per 0.1). The default of -30 dBFS suits a typical DI peaking around -14 dBFS; lower it for hot or distorted input, raise it for quiet picking. Used to scale pitch drift depth on sustained notes. |
| **Output** | -12 - +6 dB | 0 dB | Output gain applied to both channels. |

### Presets

| Preset | Timing | Push | Drift | Sensitivity | Output | Description |
|---|---|---|---|---|---|---|
| **Realistic** | 0.3 | 0.15 | 0.35 | 0.5 | 0 dB | A tighter, subtler double than the defaults: about 10-28 ms of lag, no phaser-like swirl, and about 4 cents RMS of pitch drift. |

Presets are defined in `lv2/presets.ttl` and added to the bundle at build time.

## Building

### Dependencies

- [Faust](https://faust.grame.fr/) compiler with `faust2lv2`
- Standard C/C++ build tools

### Build and Install

```sh
make            # builds the LV2 bundle
make install    # installs to ~/.lv2/
```

To install to a custom LV2 path:

```sh
make install PREFIX=/usr/lib/lv2
```

### Uninstall

```sh
make uninstall
```

## Testing

```sh
make test                   # one PASS/FAIL line per test
make test TEST_FLAGS=-v     # also print every measurement
```

The tests compile the DSP to a plain C++ class with `faust` and drive it with synthetic signals (noise, sines, tone bursts), one per modelled effect: micro-delay range per Timing, allpass phase smearing per Push, pitch drift per Drift, onset detection per Sensitivity, spectral tilt, saturation harmonics, transient softening and the wet gain bias. The delay lines' resampler (`dsp/sincdelay.lib`) is also built on its own through `tests/sincdelay_test.dsp` and compared against an ideal band-limited delay, for static and moving delays from DC to 0.4 × the sample rate, and the wet path is checked for interpolation images around high tones. They also check mono compatibility (no pitch glide after note attacks, no average cancellation below 300 Hz when the channels are summed), stability at 44.1-192 kHz, and that the factory presets name every control correctly. They need only `faust` and a C++17 compiler; `faust2lv2` and the LV2 headers aren't required.

GitHub Actions runs them on every push and pull request (`.github/workflows/tests.yml`).

## License

This project is licensed under the [GNU General Public License v3.0](LICENSE).
