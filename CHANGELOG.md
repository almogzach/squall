# Changelog

## v0.1-beta1 (2026-12-17)

First beta. Not yet tested on hardware.

- Modulation layer between the panel and the stock Beads DSP. With every
  parameter on Random (the default), Squall renders bit-identically to Beads
  in the host null test.
- Branch generator: 16-step seed per parameter, 1 to 7 branches (rotation,
  retrograde, inversion, skipping), four paths, mutation, scale quantizer for
  PITCH (7 scales).
- Bend generator: clock-synced events. TIME skips, PITCH octave jumps and
  reversals, SIZE stutter repeats, SHAPE silences.
- Clock tracker: SEED input when patched, otherwise an internal 1/2/4/8 Hz
  clock.
- Sonar: the stock gate on OUT R can follow grains (stock), Branch, Bend
  events or the clock.
- Panel: [M] + attenurandomizer assigns generators; [A] + FREEZE opens three
  option pages on the FEEDBACK, DRY/WET and REVERB knobs; [A] + SEED reseeds
  Branch; three blue blinks at power-on.
- Settings live in the 14 padding bytes of the stock State record, so the
  settings sector keeps its stock format.
- Not in this beta: Gust, Layer, Reef (delay network). Generators do not act in
  delay mode or in the wavetable synth.
