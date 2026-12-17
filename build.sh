#!/bin/bash
# Squall build: firmware, update WAV and checks.
#
# Needs arm-none-eabi-gcc 13.2 (xPack), make, git, python3 with numpy, g++.
# Set TOOLCHAIN_PATH to the toolchain folder (the one that holds bin/) if
# arm-none-eabi-gcc is not on the PATH.
#
# Usage: ./build.sh            build, test, encode, verify
#        ./build.sh --no-tests build and encode only
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$PWD
VERSION=$(cat VERSION)
NAME="Squall ${VERSION} firmware"

# The upstream encoder that knows the STM32H7 (Beads) layout.
ENCODER_COMMIT=39d95a8be305c6bc4a99fd218518d832c7ff821c

if [[ -z "${TOOLCHAIN_PATH:-}" ]]; then
  GCC=$(command -v arm-none-eabi-gcc || true)
  [[ -n "$GCC" ]] || { echo "arm-none-eabi-gcc not found; set TOOLCHAIN_PATH" >&2; exit 1; }
  TOOLCHAIN_PATH="$(dirname "$(dirname "$GCC")")/"
fi
export TOOLCHAIN_PATH

git submodule update --init eurorack
(
  cd eurorack
  git submodule update --init --depth 1 stmlib stm_audio_bootloader
  if [[ "$(git -C stm_audio_bootloader rev-parse HEAD)" != "$ENCODER_COMMIT" ]]; then
    git -C stm_audio_bootloader fetch --depth 1 origin "$ENCODER_COMMIT"
    git -C stm_audio_bootloader checkout -q "$ENCODER_COMMIT"
  fi
)
ln -sfn ../firmware eurorack/squall

cd eurorack
# The resource tables are pre-generated; keep make from regenerating them
# with the Python 2 script.
touch squall/resources.cc squall/resources.h

make -f squall/makefile -j"$(nproc)" \
  CPPFLAGS="-fno-exceptions -fno-rtti -std=gnu++14" >/tmp/squall_build.log 2>&1 \
  || { tail -40 /tmp/squall_build.log; exit 1; }
"${TOOLCHAIN_PATH}bin/arm-none-eabi-objcopy" -O binary \
  build/squall/squall.elf build/squall/squall.bin
"${TOOLCHAIN_PATH}bin/arm-none-eabi-size" build/squall/squall.elf

mkdir -p "$ROOT/out"
WAV="$ROOT/out/${NAME}.wav"
PYTHONPATH=. python3 stm_audio_bootloader/qpsk/encoder.py \
  -t stm32h7 -k -s 48000 -b 12000 -c 6000 -p 256 \
  -o "$WAV" build/squall/squall.bin
cp build/squall/squall.bin "$ROOT/out/squall-${VERSION}.bin"

if [[ "${1:-}" != "--no-tests" ]]; then
  bash squall/../test/build_host.sh
  ./build/squall_test/squall_test
  ./build/squall_test/render_stock /tmp/squall_null_stock.raw --seconds 60 >/dev/null
  ./build/squall_test/render_squall /tmp/squall_null_squall.raw --seconds 60 >/dev/null
  cmp /tmp/squall_null_stock.raw /tmp/squall_null_squall.raw
  echo "null test: Squall with generators on Random is bit-identical to Beads"
  g++ -O2 -I. -o build/demod_verify squall/../tools/demod_verify.cc \
    stm_audio_bootloader/qpsk/demodulator.cc \
    stm_audio_bootloader/qpsk/packet_decoder.cc
  for gain in 1.0 0.3 0.1; do
    ./build/demod_verify "$WAV" build/squall/squall.bin "$gain"
  done
  ./build/demod_verify "$WAV" build/squall/squall.bin 0.3 0.0 0.0
  ./build/demod_verify "$WAV" build/squall/squall.bin 0.3 2.6 0.15
fi
echo "done: $WAV"
