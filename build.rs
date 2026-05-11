use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

// The `nrf51-hal` crate conservatively defaults to 128K flash to support all
// nRF51822 variants, but the micro:bit v1.5 uses the QFAA variant which has
// 256K of flash memory. The `nrf51-hal` crate behaviour is nice for most
// projects, because we do not have to worry about hardware revisions of the
// Micro:bit, but we are trying to use all available space for the Perlin noise
// pattern, so we override the crate's `memory.x` file with our own.

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
}
