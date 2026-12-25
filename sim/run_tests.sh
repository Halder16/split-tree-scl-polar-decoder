#!/usr/bin/env bash
# Runs every testbench, plus RTL-vs-model comparison on noisy frames.
# Needs iverilog, vvp and python3. Usage: sim/run_tests.sh [frames per SNR]
# IVERILOG_FLAGS / VVP_FLAGS are passed through for unusual installs.
set -u
cd "$(dirname "$0")/.."
FRAMES=${1:-240}
OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
RTL=$(ls stuff_idk/*.v)
JOBS=${JOBS:-$(( $(nproc) > 3 ? $(nproc) - 2 : 1 ))}

build() { iverilog ${IVERILOG_FLAGS:-} -g2012 -I stuff_idk "${@:3}" -s "$1" -o "$OUT/$2" "$1.v" $RTL; }
export OUT VVP_FLAGS

bench() { # name
    local t0=$SECONDS
    ( cd "$OUT" && timeout 900 vvp ${VVP_FLAGS:-} -n "$1.vvp" ) > "$OUT/$1.log" 2>&1
    if grep -q "RESULTS\|completed\|THROUGHPUT\|EIGHT_FRAME" "$OUT/$1.log" && ! grep -qE "^ *FAIL |FAILED|TIMEOUT|WATCHDOG" "$OUT/$1.log"
    then echo "PASS  $1  $(grep -m1 RESULTS "$OUT/$1.log" | xargs)  [$((SECONDS - t0))s]"
    else echo "FAIL  $1"; grep -E "^ *FAIL |TIMEOUT|WATCHDOG|error" "$OUT/$1.log" | head -5; tail -3 "$OUT/$1.log"; fi
}
vec() { # n k snr frames seed
    local t0=$SECONDS f="$OUT/n$1_$3_$5.vec" exe="$OUT/vec$1.vvp"
    python3 sim/model.py vectors "$1" "$2" "$3" "$4" "$5" "$f" > /dev/null
    r=$(timeout 900 vvp ${VVP_FLAGS:-} -n "$exe" "+VEC=$f" | grep RESULT)
    echo "$(cut -d' ' -f2 <<< "${r:-RESULT FAIL}")  model N=$1 Eb/N0=$3  ${r#RESULT * }  [$((SECONDS - t0))s]"
}
export -f bench vec

for t in tb_*.v; do t=${t%.v}; [ "$t" = tb_vectors ] || build "$t" "$t.vvp" || echo "FAIL  build $t"; done
build tb_vectors vec32.vvp || echo "FAIL  build N=32"
build tb_vectors vec128.vvp -DPOLAR_N128 || echo "FAIL  build N=128"

{
    for t in tb_*.v; do t=${t%.v}; [ "$t" = tb_vectors ] || echo "bench $t"; done
    seed=1   # each point is split into chunks so they can run in parallel
    for s in clean 0 1 2 3 4; do for c in 1 2 3; do
        echo "vec 32 16 $s $((FRAMES / 3)) $((seed++))"; done; done
    for s in clean 1 2 3; do for c in 1 2; do
        echo "vec 128 64 $s $((FRAMES / 30 + 1)) $((seed++))"; done; done
} | xargs -P "$JOBS" -I{} bash -c '{}' | tee "$OUT/summary"
echo
if grep -q "^FAIL" "$OUT/summary"; then echo "SOME CHECKS FAILED"; exit 1; else echo "ALL CHECKS PASSED"; fi
