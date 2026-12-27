#!/bin/sh
# Check that compiled mode (tgt-cpp) works in the *installed* iverilog: build
# the tgtcpp_* regression designs with -O2, run them, and compare the output
# with vvp. Also check that every waveform format writes a file of that format.
#
# usage: tools/cpp_smoke.sh [suffix]
# iverilog and vvp must be on the PATH; suffix is the one given to
# configure --enable-suffix, if any.

iverilog=iverilog$1
vvp=vvp$1
src=$(cd "$(dirname "$0")/../ivtest" && pwd) || exit 1
tmp=$(mktemp -d) || exit 1
trap 'rm -rf "$tmp"' EXIT
cd "$tmp" || exit 1
mkdir work ivltests
cp "$src"/ivltests/tgtcpp_*.v ivltests/

count=0
failed=0
fail() {
    echo "FAILED: $1"
    failed=$((failed + 1))
}

for v in ivltests/tgtcpp_*.v; do
    count=$((count + 1))
    name=$(basename "$v" .v)
    if ! "$iverilog" -g2012 -o ref.vvp "$v" > build.log 2>&1; then
        fail "$name (vvp build)"; cat build.log; continue
    fi
    if ! "$iverilog" -g2012 -O2 -o sim_cpp "$v" > build.log 2>&1; then
        fail "$name (compiled build)"; cat build.log; continue
    fi
    "$vvp" -n ref.vvp > ref.log 2>&1 < /dev/null
    ./sim_cpp -n > cpp.log 2>&1 < /dev/null
    if ! cmp -s ref.log cpp.log; then
        fail "$name"; diff ref.log cpp.log | head -20
    fi
done

cat > dump.v <<'V'
module top;
  reg [7:0] a = 0;
  real r = 0;
  always #1 begin a = a + 3; r = r + 0.5; end
  initial begin $dumpfile("dump.out"); $dumpvars; #100 $finish; end
endmodule
V
if "$iverilog" -O2 -o sim_dump dump.v; then
    # First bytes: "$date", FST header block, LXT and LXT2 magic numbers
    for f in vcd:24646174 fst:00000000 lxt:01380004 lxt2:13800001; do
        count=$((count + 1))
        rm -f dump.out
        ./sim_dump "-${f%%:*}" > dump.log 2>&1
        rc=$?
        magic=$(od -An -tx1 -N4 dump.out 2>/dev/null | tr -d ' \n\r')
        [ "$rc" = 0 ] && [ "$magic" = "${f#*:}" ] || { fail "dump -${f%%:*} (exit $rc, starts with '$magic')"; cat dump.log; }
    done
else
    fail "dump build"
fi

echo "Compiled mode: $count checks, $failed failed."
[ "$failed" = 0 ]
