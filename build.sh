#!/bin/sh
# Build the custom firmware images. See README.md for the exact commands.
#
#   ./build.sh            pac + hal checks + a7 + dsp + packaging selftest
#   ./build.sh pac        regenerate SVDs/PAC and cargo check the PAC
#   ./build.sh hal        cargo check the HAL for both targets
#   ./build.sh a7         build the Cortex-A7 image (stable, armv7a-none-eabi)
#   ./build.sh dsp        build the Hexagon image (nightly + build-std=core)
#   ./build.sh pack       packaging selftest (offline)
set -eu
ROOT=$(cd "$(dirname "$0")" && pwd)
cd "$ROOT"

pac() {
    ( cd pac && ./build.sh --check )
}

hal() {
    cargo check -p bg95-hal --target armv7a-none-eabi
    cargo +nightly check -p bg95-hal --target hexagon-unknown-none-elf -Z build-std=core
}

a7() {
    # cwd inside a7/ so a7/.cargo/config.toml (target = armv7a-none-eabi)
    # applies; the package is selected by the cwd.
    ( cd a7/bg95-a7 && cargo build --release )
    ( cd a7/bg95-a7 && cargo build --release --target-dir ../../target/flasher --features flasher )
    mkdir -p packaging/out
    cp target/flasher/armv7a-none-eabi/release/bg95-a7 packaging/out/bg95_flasher_raw.elf
}

dsp() {
    # cwd inside dsp/ so dsp/.cargo/config.toml (target + build-std) applies.
    ( cd dsp/bg95-dsp && cargo +nightly build --release )
}

pack() {
    if [ -x packaging/build.sh ]; then
        ( cd packaging && ./build.sh )
    else
        echo "packaging/build.sh not present yet" >&2
    fi
}

case "${1:-all}" in
    pac)  pac ;;
    hal)  hal ;;
    a7)   a7 ;;
    dsp)  dsp ;;
    pack) pack ;;
    all)  pac; hal; a7; dsp; pack ;;
    *)    echo "usage: $0 [pac|hal|a7|dsp|pack|all]" >&2; exit 2 ;;
esac
