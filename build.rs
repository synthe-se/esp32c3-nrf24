//! The linker script esp-hal needs, last.
fn main() {
    if std::env::var("CARGO_FEATURE_ESP32C3").is_ok() {
        println!("cargo:rustc-link-arg=-Tlinkall.x");
    }
}
