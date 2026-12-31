use std::path::PathBuf;
use std::{env, fs};

fn main() {
    // Load defmt.x last so its section stays clear of the vector table.
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    // CH573's DMA engines keep only the low 14 bits of a buffer address, so
    // they reach the last 16 KB of SRAM only. Pin `.dma_buffer` to the top of
    // SRAM and hold the stack below it, so neither can land outside the window
    // whatever the program size.
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let script = out.join("dma_buffer.x");
    fs::write(
        &script,
        r#"
SECTIONS {
    .dma_buffer ORIGIN(RAM) + LENGTH(RAM) - 0x400 (NOLOAD) :
        { *(.dma_buffer .dma_buffer.*) } >RAM
}
ASSERT(SIZEOF(.dma_buffer) == 0 || ADDR(.dma_buffer) >= ORIGIN(RAM) + LENGTH(RAM) - 0x4000,
       ".dma_buffer must be in the last 16 KB of SRAM: the CH573 DMA engines cannot address it otherwise")
ASSERT(SIZEOF(.dma_buffer) <= 0x400, ".dma_buffer does not fit in its 1 KB reservation")
_stack_start = SIZEOF(.dma_buffer) ? ADDR(.dma_buffer) : ORIGIN(RAM) + LENGTH(RAM);
"#,
    )
    .unwrap();
    println!("cargo:rustc-link-arg-bins=-L{}", out.display());
    println!("cargo:rustc-link-arg-bins=-Tdma_buffer.x");
}
