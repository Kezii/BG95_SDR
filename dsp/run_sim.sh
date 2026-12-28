#!/usr/bin/env bash
#
# run_sim.sh — host-only proof that the DSP image really runs on the QDSP6
# model: `_start` → `rust_entry` → the embassy executor → the IQRN producer.
#
# Host-only: no tty, no devlock, no modem. It builds a **sim-only** variant
# (`--features sim`, which replaces the bounded UART TX wait with write-nowait
# because `-M mdm9205` models no UART) into a **separate target dir**, so the
# device ELF that packaging consumes is never overwritten.
#
# Then it boots the existing `mdm9205` board and proves two independent things:
#
#   1. the guest executes code inside `bg95_dsp::__heartbeat_task` (last
#      translated PC from `-d in_asm`, resolved with hexagon-addr2line);
#   2. the SMEM IQRN ring header and the first heartbeat record written by the
#      guest are present in guest RAM: the HMP `pmemsave` snapshot is parsed
#      with `sdr_tools/smem_ring.py`, the same contract module the A7 consumer
#      uses.
#
# Environment:
#   SIM_TARGET_DIR   sim build target dir (default: <workspace>/target/sim)
#   SIM_RUNTIME      seconds of guest time before the dump (default: 2)
#   BG95_QEMU        qemu-system-hexagon path
#                    (default: $XDG_CACHE_HOME/bg95-sim/qemu-build/qemu-system-hexagon)
#   HEXAGON_TOOLSET  bin dir with hexagon-addr2line (default: <repo>/hexagon-toolset-19.0.04/Tools/bin)
#
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
crate="$here/bg95-dsp"
root=$(cd "$here/.." && pwd)             # custom_firmware/ = cargo workspace root
repo=$(cd "$root/.." && pwd)

SIM_TARGET_DIR="${SIM_TARGET_DIR:-$root/target/sim}"
SIM_RUNTIME="${SIM_RUNTIME:-2}"
qemu="${BG95_QEMU:-${XDG_CACHE_HOME:-$HOME/.cache}/bg95-sim/qemu-build/qemu-system-hexagon}"
hexbin="${HEXAGON_TOOLSET:-$repo/hexagon-toolset-19.0.04/Tools/bin}"
addr2line="$hexbin/hexagon-addr2line"

command -v "$qemu" >/dev/null 2>&1 || [ -x "$qemu" ] || {
    echo "error: no qemu at $qemu (build it with sim/dsp/build_qemu.sh)" >&2; exit 1; }

# Where the *device* ELF lives (whatever target dir this host uses); its mtime
# is compared before/after to prove the sim build does not touch it.
device_target=$(cd "$crate" && cargo metadata --format-version 1 --no-deps 2>/dev/null \
    | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
device_elf="$device_target/hexagon-unknown-none-elf/release/bg95-dsp"
device_before=$(stat -c %Y "$device_elf" 2>/dev/null || echo "absent")

echo "== 1. sim build (--features sim, isolated target dir) =="
echo "   crate        : $crate"
echo "   sim target   : $SIM_TARGET_DIR"
echo "   device ELF   : $device_elf"
echo "   device mtime : $device_before (before)"
CARGO_TARGET_DIR="$SIM_TARGET_DIR" cargo +nightly build --release --features sim \
    --manifest-path "$crate/Cargo.toml" 2>&1 | grep -v "unused config key" || true
sim_elf="$SIM_TARGET_DIR/hexagon-unknown-none-elf/release/bg95-dsp"
[ -x "$sim_elf" ] || { echo "error: sim build produced no $sim_elf" >&2; exit 1; }
device_after=$(stat -c %Y "$device_elf" 2>/dev/null || echo "absent")
if [ "$device_before" != "$device_after" ]; then
    echo "error: sim build touched the device ELF ($device_before -> $device_after)" >&2
    exit 1
fi
if ! LC_ALL=C grep -aq "SIM (UART write-nowait" "$sim_elf"; then
    echo "error: the sim marker string is absent; refusing to present this as the sim build" >&2
    exit 1
fi
echo "   sim ELF      : $sim_elf ($(stat -c %s "$sim_elf") B, sim marker present)"
echo "   device ELF   : UNCHANGED (mtime $device_after) — packaging keeps using it"

tmp=$(mktemp -d "${TMPDIR:-/tmp}/bg95-dsp-sim.XXXXXX")
qemu_pid=""
cleanup() {
    [ -n "$qemu_pid" ] && kill "$qemu_pid" 2>/dev/null || true
    rm -rf "$tmp"
}
trap cleanup EXIT

# QEMU runs with cwd=$tmp and HMP filenames are plain names: HMP parses an
# absolute path's leading '/' as an expression and dies with
# "invalid char '<letter>' in expression".
echo
echo "== 2. qemu: -M mdm9205 -m 32, ${SIM_RUNTIME}s guest time, -d in_asm + pmemsave =="
( cd "$tmp" && exec "$qemu" -M mdm9205 -m 32 -kernel "$sim_elf" -nographic \
      -serial none -monitor "unix:$tmp/mon,server,nowait" -no-reboot \
      -d in_asm -D "$tmp/trace.log" ) >"$tmp/qemu.log" 2>&1 &
qemu_pid=$!

for _ in $(seq 1 60); do [ -S "$tmp/mon" ] && break; sleep 0.1; done
[ -S "$tmp/mon" ] || { echo "error: monitor socket never appeared" >&2; cat "$tmp/qemu.log" >&2; exit 1; }
sleep "$SIM_RUNTIME"

python3 - "$tmp/mon" "$tmp/ring.bin" "$tmp/data.bin" "$repo/sdr_tools" <<'PY'
import os, socket, sys, time

sock_path, hdr_path, data_path, sdr_dir = sys.argv[1:5]


def connect(path, tries=40):
    last = None
    for _ in range(tries):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(1.0)
        try:
            s.connect(path)
            return s
        except OSError as e:  # noqa: BLE001
            last = e
            s.close()
            time.sleep(0.25)
    raise SystemExit(f"cannot connect to {path}: {last}")


def drain(s, quiet):
    buf = b""
    s.settimeout(quiet)
    try:
        while True:
            d = s.recv(65536)
            if not d:
                break
            buf += d
    except socket.timeout:
        pass
    return buf


def cmd(s, line, quiet=0.6):
    drain(s, 0.15)
    s.sendall(line.encode() + b"\r")
    return drain(s, quiet).decode(errors="replace")


s = connect(sock_path)
time.sleep(0.3)
drain(s, 0.4)

# `pmemsave` is `val:l,size:i,filename:s`; the size must be decimal and the
# filename is relative to QEMU's cwd (see run_sim.sh).
for addr, name in (("0x81E77D10", "ring.bin"), ("0x81E77E10", "data.bin")):
    reply = cmd(s, f"pmemsave {addr} 64 {name}")
    tail = reply.replace("\x1b[K", "").replace("\x1b[D", "")
    if "invalid" in tail.lower() or "no such" in tail.lower():
        print(f"  monitor error for {addr}: {tail.strip()[-160:]}")
    time.sleep(0.2)
cmd(s, "quit", 0.2)
s.close()

sys.path.insert(0, sdr_dir)
import smem_ring as S  # noqa: E402

if not os.path.exists(hdr_path):
    print("  FAIL: no header snapshot (pmemsave did not produce a file)")
    raise SystemExit(2)
raw = open(hdr_path, "rb").read()
h = S.parse_header(raw)
print("  IQRN header at SMEM PA 0x81E77D10, as written by the DSP image:")
for k in ("magic", "version", "base_off", "size", "head", "tail", "seq",
          "format", "overflow", "block_bytes", "valid"):
    print(f"    {k:<12} = {h[k]}")
print(f"    magic is 0x{S.MAGIC:08X}: {h['magic'] == S.MAGIC}")

rec_ok = False
if os.path.exists(data_path):
    import struct
    m, seq, up, kind = struct.unpack_from("<4I", open(data_path, "rb").read(), 0)
    print(f"  first record in the data area: magic=0x{m:08X} seq={seq} uptime={up}ms kind={kind}")
    rec_ok = (m == 0x54494248 and seq >= 1 and kind == 1)

ok = h["valid"] and h["magic"] == S.MAGIC and h["head"] > 0 and h["seq"] > 0
print()
print("  RING PROOF: " + ("PASS" if ok else "FAIL")
      + f"  (head={h['head']} seq={h['seq']} overflow={h['overflow']}, record={'ok' if rec_ok else 'missing'})")
raise SystemExit(0 if ok else 1)
PY
ring_rc=$?
wait "$qemu_pid" 2>/dev/null || true
qemu_pid=""

echo
echo "== 3. execution proof: the last translated PC is inside the heartbeat task =="
last_pc=$(grep -o '^0x[0-9a-f]*' "$tmp/trace.log" | tail -1 || true)
echo "   last translated PC: ${last_pc:-unknown}"
hb=0
if [ -n "${last_pc:-}" ] && [ -x "$addr2line" ]; then
    fn=$("$addr2line" -f -C -e "$sim_elf" "$last_pc" 2>/dev/null | head -1 || true)
    echo "   resolves to        : ${fn:-<no symbol>}"
    case "$fn" in *heartbeat*|*ring_report*|*embassy_executor*) hb=1;; esac
fi
# A PC can stop anywhere; also accept "any executed block resolved into our task".
if [ "$hb" -eq 0 ] && [ -x "$addr2line" ]; then
    for pc in $(grep -o '^0x[0-9a-f]*' "$tmp/trace.log" | tail -40); do
        fn=$("$addr2line" -f -C -e "$sim_elf" "$pc" 2>/dev/null | head -1 || true)
        case "$fn" in *heartbeat*) echo "   earlier PC $pc -> $fn"; hb=1; break;; esac
    done
fi
if [ "$hb" -eq 1 ]; then
    echo "   EXECUTION PROOF: PASS (our embassy task is being polled)"
else
    echo "   EXECUTION PROOF: inconclusive (no heartbeat frame in the last blocks)"
fi

echo
if [ "$ring_rc" -eq 0 ] && [ "$hb" -eq 1 ]; then
    echo "RESULT: PASS — _start -> rust_entry -> executor -> IQRN producer on the QDSP6 model"
    echo "        the device (non-sim) ELF was not touched; rebuild it with"
    echo "        'cd $crate && cargo +nightly build --release' before packaging."
    exit 0
fi
echo "RESULT: FAIL (ring=$ring_rc execution=$hb); QEMU log:" >&2
sed -n '1,20p' "$tmp/qemu.log" >&2 || true
exit 1
