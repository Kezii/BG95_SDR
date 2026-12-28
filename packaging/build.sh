#!/usr/bin/env bash
# W5 -- offline packaging pipeline for the BG95-M3 custom firmware.
#
#   ./build.sh            selftest + package any built ELF + validate
#   ./build.sh --selftest only the stock round-trip
#
# ELF lookup order (first existing file wins):
#   1. $A7_ELF / $DSP_ELF                      explicit override
#   2. ../target/<triple>/release/<bin>        workspace target-dir
#   3. ../<crate>/target/<triple>/release/<bin>  per-crate target-dir
#   4. $CARGO_TARGET_DIR/<triple>/release/<bin>  (relative to custom_firmware/)
#
# Nothing here touches the modem: no tty, no DIAG, no lease, no flash.
set -euo pipefail
cd "$(dirname "$0")"

OUT=out
LOOKED=()
RESOLVED_ELF=""
RESOLVED_SRC=""

resolve_elf() {
    # $1 explicit path (may be empty), $2 binary name, $3 triple, $4 crate dir
    local explicit=$1 bin=$2 triple=$3 crate=$4 c
    RESOLVED_ELF=""
    RESOLVED_SRC=""
    LOOKED=("../target/$triple/release/$bin"
            "../$crate/target/$triple/release/$bin")
    if [[ -n "$explicit" ]]; then
        if [[ -f "$explicit" ]]; then
            RESOLVED_ELF=$explicit
            RESOLVED_SRC="\$A7_ELF/\$DSP_ELF"
            return 0
        fi
        echo "warning: explicit ELF path does not exist: $explicit" >&2
        LOOKED=("$explicit" "${LOOKED[@]}")
    fi
    if [[ -n "${CARGO_TARGET_DIR:-}" ]]; then
        if [[ "$CARGO_TARGET_DIR" = /* ]]; then
            LOOKED+=("$CARGO_TARGET_DIR/$triple/release/$bin")
        else
            # a relative CARGO_TARGET_DIR is relative to custom_firmware/
            LOOKED+=("../$CARGO_TARGET_DIR/$triple/release/$bin")
        fi
    fi
    for c in "${LOOKED[@]}"; do
        if [[ -f "$c" ]]; then
            RESOLVED_ELF=$c
            if [[ "$c" == ../target/* ]]; then
                RESOLVED_SRC="workspace target-dir"
            elif [[ "$c" == ../"$crate"/target/* ]]; then
                RESOLVED_SRC="crate target-dir"
            else
                RESOLVED_SRC="CARGO_TARGET_DIR"
            fi
            return 0
        fi
    done
    return 1
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
fi

if [[ "${1:-}" == "--selftest" ]]; then
    echo "############################################################"
    echo "# W5 packaging: selftest"
    echo "############################################################"
    python3 mkimage.py --selftest
    exit $?
fi

rc=0
mkdir -p "$OUT"
# drop the previous run's images so the summary never reports a stale artifact
rm -f "$OUT/apps.mbn" "$OUT/apps.manifest.json" \
      "$OUT/qdsp6sw.mbn" "$OUT/qdsp6sw.manifest.json"

package() {
    # $1 binary, $2 machine, $3 image base, $4 output name, $5 triple,
    # $6 crate dir, $7 e_flags
    local bin=$1 machine=$2 base=$3 name=$4 triple=$5 crate=$6 flags=$7
    local explicit=""
    if [[ "$machine" == "arm" ]]; then explicit=${A7_ELF:-}; else explicit=${DSP_ELF:-}; fi

    echo
    echo "############################################################"
    echo "# W5 packaging: $name ($machine)"
    echo "############################################################"
    if ! resolve_elf "$explicit" "$bin" "$triple" "$crate"; then
        echo "[not built yet] $bin"
        echo "  looked in:"
        printf '    %s\n' "${LOOKED[@]}"
        echo "  build it with:"
        if [[ "$machine" == "arm" ]]; then
            echo "    (cd custom_firmware/a7 && cargo build --release)"
        else
            echo "    (cd custom_firmware/dsp && cargo +nightly build --release -Z build-std=core)"
        fi
        return 0
    fi
    echo "using ELF: $RESOLVED_ELF  ($RESOLVED_SRC)"
    if ! python3 mkimage.py \
        --elf "$RESOLVED_ELF" \
        --out "$OUT/$name" \
        --machine "$machine" \
        --image-base "$base" \
        --entry auto \
        --flags "$flags" \
        --sign none; then
        echo "[FAIL] mkimage refused $RESOLVED_ELF" >&2
        return 1
    fi
    if ! python3 validate.py "$OUT/$name"; then
        echo "[FAIL] $OUT/$name does not validate" >&2
        return 1
    fi
    return 0
}

if ! package bg95-a7  arm     0x81300000 apps.mbn   armv7a-none-eabi           a7  0x05000002; then rc=1; fi
if ! package bg95-dsp hexagon 0x80000000 qdsp6sw.mbn hexagon-unknown-none-elf dsp 0x67;       then rc=1; fi

if [[ -f "$OUT/apps.mbn" && -f "$OUT/qdsp6sw.mbn" ]]; then
    echo
    echo "############################################################"
    echo "# W5 packaging: selftest"
    echo "############################################################"
    if ! python3 mkimage.py --selftest; then
        rc=1
    fi
fi

echo
echo "############################################################"
echo "# summary"
echo "############################################################"
ls -l "$OUT" 2>/dev/null | grep -v '^total' || true
for f in "$OUT/apps.mbn" "$OUT/qdsp6sw.mbn"; do
    if [[ -f "$f" ]]; then
        echo "packaged: $f ($(stat -c%s "$f") B) + $(basename "${f%.mbn}").manifest.json"
    else
        echo "not packaged: $f"
    fi
done
if [[ "$rc" -ne 0 ]]; then
    echo "RESULT: FAIL"
else
    echo "RESULT: PASS (no device access, no flash)"
fi
exit "$rc"
