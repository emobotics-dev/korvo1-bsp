fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    if cfg!(feature = "psram") {
        // PSRAM timing calibration is unreliable at opt-level 0.
        let opt = std::env::var("OPT_LEVEL").unwrap_or_default();
        if opt == "0" {
            panic!(
                "korvo1-bsp: the `psram` feature requires opt-level > 0 \
                 (set [profile.dev] opt-level = \"s\")"
            );
        }
    }
}
