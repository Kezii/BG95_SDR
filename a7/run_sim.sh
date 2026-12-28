#!/usr/bin/env bash
# run_sim.sh — load the Rust bg95-a7 image into the sim/a7 `mdm9205-a7` board
# and print what came out of the console UART.
#
# This is NOT a boot and it never touches the bench: no tty, no devlock, no
# device.
#
# Usage:
#   custom_firmware/a7/run_sim.sh                 # build (--features sim) + run
#   custom_firmware/a7/run_sim.sh --no-build
#   custom_firmware/a7/run_sim.sh --timeout 5 --out /tmp/opencode/a7sim
#   custom_firmware/a7/run_sim.sh --elf PATH      # use an existing ELF as-is
#   custom_firmware/a7/run_sim.sh --smem-demo      # + a synthetic IQRN producer
#   custom_firmware/a7/run_sim.sh --mbox-demo      # + one synthetic D7RQ request
#   custom_firmware/a7/run_sim.sh --mbox-demo --mbox-op all   # PING..COUNTER
#
# The `sim` build goes to its own target dir (default
# `custom_firmware/target/sim`) so it can never overwrite the device ELF at
# `custom_firmware/target/armv7a-none-eabi/release/bg95-a7`.  That device ELF
# is produced only by `./build.sh a7` (or `cargo build -p bg95-a7 --release`);
# this script never touches it.
#
# `--smem-demo` preloads a valid IQRN header and 1 KiB of ramp data at
# PA 0x81e52000 (the sim's DDR is plain RAM there, so this is a *fake
# producer*, not the DSP).  Expect one
#   ring: head=1024 seq=1 bytes=1024 (checksum 0x0001fe00, total 1024)
# line.  The real producer is issue #26.
#
# `--mbox-demo` preloads one `D7RQ` request at PA 0x81e88000 (SMEM+0x36000) and
# checks the A7's `mbox:` log line (custom_firmware/docs/repl_demo.md).  With
# `--mbox-op all` it runs PING, INFO, TIME, COUNTER and ECHO in turn (not PMIC:
# the sim has no SPMI arbiter, so that op would be an external abort) and
# prints PASS/FAIL per op.
#
# Env:
#   A7_QEMU         qemu-system-arm from sim/a7/build_qemu.sh
#   A7_BUILD_DIR    its build dir (default /tmp/opencode/mdm9205-a7-build)
#   SIM_TARGET_DIR  target dir for the sim build (default target/sim)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
CRATE="$HERE/bg95-a7"
EXTRACT="$REPO/sim/a7/extract_segments.py"
BUILD_DIR="${A7_BUILD_DIR:-/tmp/opencode/mdm9205-a7-build}"
QEMU="${A7_QEMU:-$BUILD_DIR/qemu-system-arm}"
SIM_TARGET_DIR="${SIM_TARGET_DIR:-$REPO/custom_firmware/target/sim}"

OUT=""
TIMEOUT=10
BUILD=1
ELF=""
SMEM_DEMO=0
MBOX_DEMO=0
MBOX_OP=1

while [ $# -gt 0 ]; do
    case "$1" in
        --out) OUT="$2"; shift 2 ;;
        --timeout) TIMEOUT="$2"; shift 2 ;;
        --elf) ELF="$2"; shift 2 ;;
        --no-build) BUILD=0; shift ;;
        --smem-demo) SMEM_DEMO=1; shift ;;
        --mbox-demo) MBOX_DEMO=1; shift ;;
        --mbox-op) MBOX_OP="$2"; shift 2 ;;
        -h|--help) sed -n '2,40p' "$0"; exit 0 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done

if [ -z "$OUT" ]; then
    OUT="$(mktemp -d /tmp/opencode/a7sim.XXXXXX)"
else
    mkdir -p "$OUT"
fi

if [ "$BUILD" = 1 ]; then
    # Built from the *crate* directory: custom_firmware/a7 has no manifest of
    # its own, so a build there would resolve to the workspace default members
    # (bg95-pac + bg95-hal) and not produce this image.
    #
    # CARGO_TARGET_DIR keeps the `sim` variant out of the device artifact:
    # <custom_firmware>/target/armv7a-none-eabi/release/bg95-a7 is the file W5
    # packages, and this build cannot reach it.
    echo "== build ($CRATE, --release --features sim -> $SIM_TARGET_DIR)"
    ( cd "$CRATE" && CARGO_TARGET_DIR="$SIM_TARGET_DIR" \
        cargo build --release --features sim )
fi

if [ -z "$ELF" ]; then
    # The sim artifact lives in its own target dir (see above), so reading it
    # here can never pick up the device build.
    ELF="$SIM_TARGET_DIR/armv7a-none-eabi/release/bg95-a7"
fi
[ -f "$ELF" ] || {
    echo "error: ELF not found: $ELF" >&2
    echo "       (run without --no-build once, or pass --elf PATH)" >&2
    exit 1
}
[ -x "$QEMU" ] || { echo "error: $QEMU missing (run sim/a7/build_qemu.sh)" >&2; exit 1; }

echo "== elf $ELF"
llvm-objdump -f "$ELF" | sed -n '1,8p'

echo "== extract loadable segments -> $OUT/segments"
python3 "$EXTRACT" --elf "$ELF" --out "$OUT/segments"

mapfile -t SEGS < <(python3 - "$OUT/segments/manifest.json" <<'PY'
import json, sys
m = json.load(open(sys.argv[1]))
for s in m["segments"]:
    print(f'{s["file"]} {s["vaddr"]}')
PY
)
if [ "${#SEGS[@]}" -eq 0 ]; then
    echo "error: no loadable segment in 0x80000000..0x82000000 — cannot load" >&2
    exit 1
fi
ENTRY="$(python3 -c "import json;print(hex(json.load(open('$OUT/segments/manifest.json'))['entry']))")"

SEG_ARGS=()
for seg in "${SEGS[@]}"; do
    set -- $seg
    SEG_ARGS+=(-device "loader,file=$OUT/segments/$1,addr=$2,force-raw=on")
done

# One QEMU run.  $1 = case name (subdirectory), $2 = timeout, rest = extra
# `-device loader,...` arguments.  Prints the case directory on stdout.
run_case() {
    local name="$1" tmo="$2"
    shift 2
    local d="$OUT/$name"
    mkdir -p "$d"
    local args=(
        -M mdm9205-a7
        -cpu cortex-a7
        -m 32M
        -display none
        -serial "file:$d/uart.txt"
        -no-reboot
        -d in_asm,guest_errors
        -D "$d/qemu.log"
        "${SEG_ARGS[@]}"
    )
    args+=("$@")
    args+=(-device "loader,addr=$ENTRY,cpu-num=0")
    set +e
    timeout "$tmo" "$QEMU" "${args[@]}" >/dev/null 2>&1
    local rc=$?
    set -e
    case "$rc" in
        0|124) : ;;
        *) echo "note: qemu exited with $rc (see $d/qemu.log)" >&2 ;;
    esac
    echo "$d"
}

print_uart() {
    echo "== UART ($1/uart.txt)"
    if [ -s "$1/uart.txt" ]; then
        cat "$1/uart.txt"
    else
        echo "(empty)"
    fi
}

if [ "$MBOX_DEMO" = 1 ]; then
    # One request per run: the block carries a single request and nothing
    # advances seq after boot, so a second request cannot arrive in one run.
    if [ "$MBOX_OP" = "all" ]; then
        OPS="1 2 3 4 5"   # PING INFO TIME COUNTER ECHO (no PMIC: see header)
    else
        OPS="$MBOX_OP"
    fi
    fails=0
    for op in $OPS; do
        req="$OUT/mbox_req_$op.bin"
        echo "== mbox demo: op $op -> PA 0x81e88000 (SMEM+0x36000)"
        python3 "$HERE/mk_mbox_req.py" "$req" --op "$op"
        d="$(run_case "mbox-$op" 3 -device "loader,file=$req,addr=0x81e88000,force-raw=on")"
        line="$(grep -m1 "^mbox: op=$op " "$d/uart.txt" 2>/dev/null || true)"
        ok=0
        if [ -n "$line" ] && printf '%s' "$line" | grep -q 'status=0'; then
            case "$op" in
                1) printf '%s' "$line" | grep -q 'a7-pong' && ok=1 ;;
                2) printf '%s' "$line" | grep -q 'arg0=0x410fc075' && ok=1 ;;
                3) printf '%s' "$line" | grep -q 'arg0=0x' && ok=1 ;;
                4) printf '%s' "$line" | grep -q 'arg0=0x00000001' && ok=1 ;;
                5) printf '%s' "$line" | grep -q 'data="hello-a7"' && ok=1 ;;
                *) ok=1 ;;
            esac
        fi
        if [ "$ok" = 1 ]; then
            echo "== mbox op $op: PASS"
            echo "   $line"
        else
            echo "== mbox op $op: FAIL (expected a 'mbox: op=$op ... status=0' line)"
            print_uart "$d"
            fails=$((fails + 1))
        fi
    done
    echo
    if [ "$fails" -eq 0 ]; then
        echo "== mbox-demo: PASS ($(echo $OPS | wc -w) op(s))"
        exit 0
    fi
    echo "== mbox-demo: FAIL ($fails op(s))"
    exit 1
fi

EXTRA=()
if [ "$SMEM_DEMO" = 1 ]; then
    echo "== smem demo: synthetic IQRN header + 1 KiB ramp at PA 0x81e52000"
    python3 "$HERE/mk_smem_demo.py" "$OUT/smem_demo.bin"
    EXTRA+=(-device "loader,file=$OUT/smem_demo.bin,addr=0x81e52000,force-raw=on")
fi

d="$(run_case run "$TIMEOUT" "${EXTRA[@]}")"
cp "$d/uart.txt" "$OUT/uart.txt" 2>/dev/null || true

print_uart "$OUT"
echo
echo "== qemu log tail ($d/qemu.log)"
tail -n 20 "$d/qemu.log" 2>/dev/null || true
echo
echo "log:  $d/qemu.log"
echo "uart: $OUT/uart.txt"
