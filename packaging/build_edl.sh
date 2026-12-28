#!/usr/bin/env bash
# build_edl.sh -- One-command production build for BG95SDR volatile EDL artifacts:
#   1. Cortex-A7 Rust Embassy firmware (`bg95-a7`, both `edl` and `sim` profiles)
#   2. Hexagon QDSP6v67 volatile OCIMEM DSP binary (`packaging/out/bg95_dsp_edl.bin`)
#   3. Qualcomm PBL-ready multi-image EDL ELF (`packaging/out/bg95_a7_edl.elf`)
#   4. SoapySDR 0.9.0 C++17 plugin & CLI (`soapy_bg95_usb/build/libbg95UsbSdrSupport.so`)
#
# Usage:
#   ./packaging/build_edl.sh [--xbl-sec /path/to/xbl_sec.bin|sbl.bin|prog_firehose_nand_mdm9x05.elf]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

XBL_SEC="${BG95_XBL_SEC:-}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --xbl-sec)
            XBL_SEC="${2:-}"
            shift 2
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

if [[ -z "${XBL_SEC}" ]]; then
    for cand in \
        "${FW_ROOT}/packaging/out/xbl_sec.bin" \
        "${FW_ROOT}/packaging/xbl_sec.bin" \
        "${FW_ROOT}/packaging/prog_firehose_nand_mdm9x05.elf"
    do
        if [[ -f "${cand}" ]]; then
            XBL_SEC="${cand}"
            break
        fi
    done
fi

echo "[1/5] Building Cortex-A7 Rust Embassy firmware (edl profile)..."
(
    cd "${FW_ROOT}/a7/bg95-a7"
    cargo build --release --offline --target armv7a-none-eabi \
        --target-dir "${FW_ROOT}/target/edl" --features edl
)

echo "[2/5] Building Cortex-A7 Rust Embassy firmware (sim profile for QEMU)..."
(
    cd "${FW_ROOT}/a7/bg95-a7"
    cargo build --release --offline --target armv7a-none-eabi \
        --target-dir "${FW_ROOT}/target/sim" --features sim
)

echo "[3/5] Building Hexagon QDSP6v67 volatile OCIMEM DSP image..."
make -C "${FW_ROOT}/dsp/edl_stub" all

echo "[4/5] Packaging PBL-compatible volatile EDL ELF (bg95_a7_edl.elf)..."
EDL_RAW_ELF="${FW_ROOT}/target/edl/armv7a-none-eabi/release/bg95-a7"
EDL_OUT_ELF="${FW_ROOT}/packaging/out/bg95_a7_edl.elf"
MKIMAGE_ARGS=(
    --elf "${EDL_RAW_ELF}"
    --out "${EDL_OUT_ELF}"
    --flags 0x0
    --image-id 5
    --info-vaddr 0x81E51000
    --sign none
)
if [[ -n "${XBL_SEC}" && -f "${XBL_SEC}" ]]; then
    echo "      Using XBL_SEC donor: ${XBL_SEC}"
    MKIMAGE_ARGS+=(--xbl-sec "${XBL_SEC}")
else
    echo "      WARNING: xbl_sec.bin not found; building without --xbl-sec!" >&2
    echo "      Extract via 'python3 tools/bg95_extract_xbl_sec.py --out packaging/out/xbl_sec.bin'" >&2
    echo "      or pass --xbl-sec <xbl_sec.bin|sbl.bin> (or set BG95_XBL_SEC) for physical BG95-M3 PBL boot." >&2
fi
python3 "${FW_ROOT}/packaging/mkimage.py" "${MKIMAGE_ARGS[@]}"

echo "[5/5] Building SoapySDR C++17 plugin & CLI tools..."
cmake -S "${FW_ROOT}/soapy_bg95_usb" -B "${FW_ROOT}/soapy_bg95_usb/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "${FW_ROOT}/soapy_bg95_usb/build" -j"$(nproc)"

echo ""
echo "=== BG95SDR Build Complete ==="
ls -lh \
    "${EDL_OUT_ELF}" \
    "${FW_ROOT}/packaging/out/bg95_dsp_edl.bin" \
    "${FW_ROOT}/soapy_bg95_usb/build/libbg95UsbSdrSupport.so" \
    "${FW_ROOT}/soapy_bg95_usb/build/bg95_edl_load" \
    "${FW_ROOT}/soapy_bg95_usb/build/test_soapy_client"
