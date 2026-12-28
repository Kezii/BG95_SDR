// Build plumbing for the A7 image.
//
// The link is driven by `arm-none-eabi-gcc` (the target's default linker
// driver), so linker-script flags must be wrapped in `-Wl,`.  An absolute
// script path is used because cargo's working directory for the link step is
// not the crate root (the global ~/.cargo/config.toml also redirects
// target-dir to /tmp/cargo, so nothing may assume `<crate>/target`).
//
// No external toolchain object is linked: -nostdlib -nostartfiles, and Rust
// supplies everything else (compiler_builtins included).

use std::env;

fn main() {
    let dir = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");
    let script = if env::var_os("CARGO_FEATURE_EDL").is_some() {
        "link_edl.x"
    } else {
        "link.ld"
    };
    println!("cargo:rerun-if-changed=link.ld");
    println!("cargo:rerun-if-changed=link_edl.x");
    println!("cargo:rustc-link-arg=-nostdlib");
    println!("cargo:rustc-link-arg=-nostartfiles");
    println!("cargo:rustc-link-arg=-Wl,-T,{dir}/{script}");
    println!("cargo:rustc-link-arg=-Wl,--build-id=none");
    // The image is fully static; never emit a dynamic section.
    println!("cargo:rustc-link-arg=-Wl,--no-dynamic-linker");
}
