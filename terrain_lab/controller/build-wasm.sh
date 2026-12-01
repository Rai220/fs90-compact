#!/bin/sh
set -eu
cd "$(dirname "$0")"
: "${CLANG:=clang++}"
if test -z "${WASM_LD:-}"; then
  WASM_LD=$(command -v wasm-ld || true)
  if test -z "$WASM_LD"; then
    compiler=$(command -v rustc || echo "$HOME/.cargo/bin/rustc")
    sysroot=$("$compiler" --print sysroot)
    export DYLD_LIBRARY_PATH="$sysroot/lib${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
    WASM_LD=$(find "$sysroot/lib/rustlib" -name wasm-ld -type f | head -1)
  fi
fi
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
compile(){
  "$CLANG" --target=wasm32-unknown-unknown -std=c++17 -DTERRAIN_BROWSER_MATH -Oz -fno-rtti -fno-exceptions -ffreestanding -fno-builtin "$@"
}
compile -c wasm-memory.cpp -o "$work/wasm-memory.o"
for profile in policy bank-stance bank-stop arm-start swing-clearance edge-swing crawl terrain-auto traverse descent bank-stride; do
  extra_exports=
  if test "$profile" = arm-start || test "$profile" = swing-clearance || test "$profile" = edge-swing || test "$profile" = crawl || test "$profile" = terrain-auto || test "$profile" = traverse || test "$profile" = descent || test "$profile" = bank-stride; then
    shape_flag=
    if test "$profile" = swing-clearance; then shape_flag=-DTERRAIN_CLEARANCE_SWING; fi
    if test "$profile" = edge-swing; then shape_flag=-DTERRAIN_EDGE_SWING; fi
    if test "$profile" = crawl; then shape_flag="-DTERRAIN_EDGE_SWING -DTERRAIN_CRAWL"; fi
    if test "$profile" = terrain-auto; then shape_flag=-DTERRAIN_ROUTE_AUTO; fi
    if test "$profile" = traverse || test "$profile" = descent || test "$profile" = bank-stride; then shape_flag="-DTERRAIN_ROUTE_AUTO -DTERRAIN_TRAVERSE"; fi
    if test "$profile" = descent; then shape_flag="$shape_flag -DTERRAIN_DESCENT"; fi
    if test "$profile" = bank-stride; then shape_flag="$shape_flag -DTERRAIN_BANK_STRIDE"; fi
    compile -DTERRAIN_ARM_IMU $shape_flag -c policy.cpp -o "$work/policy.o"
    extra_exports="--export=armReset --export=armSample --export=armAngle --export=armCount --export=armSeed --export=armGait --export=kneeRate --export=kneeLegs"
    if test "$profile" = edge-swing; then extra_exports="$extra_exports --export=edgeShape"; fi
    if test "$profile" = crawl; then extra_exports="$extra_exports --export=edgeShape --export=crawlMask --export=crawlHz"; fi
    if test "$profile" = traverse || test "$profile" = descent || test "$profile" = bank-stride; then extra_exports="$extra_exports --export=supportStrength --export=crossTrack --export=courseTurn"; fi
    if test "$profile" = descent; then extra_exports="$extra_exports --export=descentShift"; fi
    if test "$profile" = terrain-auto || test "$profile" = traverse || test "$profile" = descent || test "$profile" = bank-stride; then extra_exports="$extra_exports --export=edgeShape --export=gaitMode --export=transition --export=planeSide --export=planeFore --export=planeFresh --export=rangeCorrection"; fi
  elif test "$profile" = bank-stop; then
    compile -DTERRAIN_BANK_STANCE -DTERRAIN_BANK_STOP -c policy.cpp -o "$work/policy.o"
  elif test "$profile" = bank-stance; then
    compile -DTERRAIN_BANK_STANCE -c policy.cpp -o "$work/policy.o"
  else
    compile -c policy.cpp -o "$work/policy.o"
  fi
"$WASM_LD" --no-entry --allow-undefined --strip-all --export=reset --export=measured --export=sensors \
  --export=target --export=state --export=reason --export=speed --export=attempts --export=tilt --export=relief --export=clearance --export=groundReady --export=groundGrade --export=courseError --export=valid --export=stepHeight --export=referenceReady --export=floorLevel --export=localRise \
  $extra_exports "$work/policy.o" "$work/wasm-memory.o" -o "../lab/$profile.wasm"
done
compile -c leg-policy.cpp -o "$work/leg.o"
"$WASM_LD" --no-entry --allow-undefined --strip-all --export=legLastSample --export=legReset \
  --export=legTarget --export=legPressTarget --export=legCoord --export=legFault "$work/leg.o" "$work/wasm-memory.o" -o ../lab/leg-test.wasm
compile -c radio-policy.cpp -o "$work/radio.o"
"$WASM_LD" --no-entry --strip-all --export=resetRadio --export=invalidateRadio --export=radioOwner --export=radioGeneration \
  --export=radioRelease --export=radioTimeout --export=radioAccept "$work/radio.o" "$work/wasm-memory.o" -o ../lab/radio.wasm
