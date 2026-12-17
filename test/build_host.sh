#!/bin/bash
# Builds the host test programs from eurorack/ (where squall -> ../firmware).
# Usage: bash squall/test/build_host.sh   (run from eurorack/)
set -e
OUT=build/squall_test
mkdir -p $OUT
FLAGS="-O2 -g -std=gnu++14 -Wall -Werror -Wno-unused-local-typedefs -I. -DTEST"
STMLIB="stmlib/utils/random.cc stmlib/dsp/units.cc stmlib/dsp/atan.cc"

common() {  # $1 = package (beads or squall)
  echo "$1/dsp/processor.cc $1/dsp/delay_clock.cc $1/dsp/delay_controller.cc \
        $1/dsp/mu_law.cc $1/dsp/trigger_generator.cc $1/resources.cc"
}

g++ $FLAGS -DSTOCK -o $OUT/render_stock squall/../test/render.cc $(common beads) $STMLIB
g++ $FLAGS -o $OUT/render_squall squall/../test/render.cc $(common squall) \
    squall/dsp/squall_modulator.cc $STMLIB
g++ -Isquall/../test/stubs $FLAGS -o $OUT/squall_test squall/../test/squall_test.cc \
    squall/dsp/squall_modulator.cc squall/ui.cc stmlib/system/system_clock.cc \
    $(common squall) $STMLIB
echo "built: $OUT/render_stock $OUT/render_squall $OUT/squall_test"
