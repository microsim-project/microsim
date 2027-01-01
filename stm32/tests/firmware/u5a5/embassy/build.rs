//! Passes the linker the script of cortex-m-rt. embassy-stm32 has `memory.x`.

fn main() {
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
}
