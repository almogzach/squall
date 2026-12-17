# Squall

Alternative firmware for the Mutable Instruments Beads granular processor.
Squall keeps Beads' grain, delay and reverb code and swaps the plain random
modulation of the four attenurandomizers for generators you pick per
parameter: **Branch** (evolving, branching sequences), **Bend** (clock-synced
glitch events), and a **Sonar** gate on OUT R.

Not a Mutable Instruments product. Built on the MIT-licensed Beads source.

- Status: `v0.1-beta1`, untested on hardware. See `CHANGELOG.md`.
- Install: play `out/Squall <version> firmware.wav` into Beads in update mode
  (hold FREEZE while powering on), exactly like a stock update. See the user
  manual for the full procedure and recovery.

## Build

```
TOOLCHAIN_PATH=/path/to/xpack-arm-none-eabi-gcc-13.2.1-1.1/ ./build.sh
```

`build.sh` initialises the pinned `eurorack` submodule (pichenettes/eurorack
@ f4cfa76), moves its `stm_audio_bootloader` to the upstream commit that knows
the STM32H7 layout (39d95a8), links `eurorack/squall -> ../firmware`, builds
the firmware and update WAV into `out/`, then runs:

- `test/squall_test`: generator logic, knob controller, UI gestures (with
  driver stubs) and a fuzzed render through the whole processor;
- the null test: a 60 s scripted render through stock Beads and through Squall
  with its generators on Random, compared byte for byte;
- `tools/demod_verify`: decodes the WAV with the bootloader's own demodulator
  at three levels and with simulated flash-write stalls.

Host tests prove the logic on a PC. They are not a hardware test.

## Layout

- `firmware/`: the Beads source with Squall's changes (`dsp/squall_*`, `ui.*`,
  `settings.*`, `dsp/processor.*`, `dsp/delay_granular_player.h`).
- `test/`: host tests and render harness.
- `tools/`: WAV decoder check.
