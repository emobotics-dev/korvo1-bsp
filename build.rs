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

    // `app_desc!()` under `identity` expands `env!("KORVO1_BSP_BUILD_MARK")`,
    // so without this the feature does not compile at all — which is how it sat
    // broken: nothing in the repository could satisfy its own contract.
    //
    // `CARGO_FEATURE_IDENTITY` rather than `cfg!(feature = "identity")`: cargo
    // does not pass `--cfg feature=...` to build scripts, so the `cfg!` above
    // is in fact always false and is left alone only because it is pre-existing
    // and harmless. This is the spelling that actually works.
    //
    // 5 hex characters, because `korvo1-bsp/console_flood/` already spends 25
    // of the 31 bytes `EspAppDesc::version` holds and a dirty tree adds a `+`
    // on top of the hash width. `korvo1_bsp_build`'s docs carry the full
    // budget.
    //
    // A CONSUMER does this in its own build.rs instead, against its own git
    // state; this call covers only the examples in this package.
    if std::env::var_os("CARGO_FEATURE_IDENTITY").is_some() {
        korvo1_bsp_build::emit_identity_env("", 5);
    }
}
