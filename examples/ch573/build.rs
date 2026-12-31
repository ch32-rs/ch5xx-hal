fn main() {
    // Load defmt.x last so its section stays clear of the vector table.
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
}
