// SPDX-License-Identifier: MIT OR Apache-2.0
//! Build-time helper for `korvo1-bsp`'s `identity` feature.
//!
//! Call [`emit_identity_env`] once from a consumer's own `build.rs` to set
//! `KORVO1_BSP_BUILD_MARK` — the env var `korvo1_bsp::app_desc!()` requires
//! when the BSP's `identity` feature is enabled. Without it that macro does not
//! expand and the feature cannot be used at all, which is the gap this crate
//! closes: the feature existed, and nothing in the repository could satisfy its
//! contract.
//!
//! Host-only and `std`: this is *build*-time infrastructure, and nothing it
//! depends on is ever linked into firmware — its one dependency
//! (`vergen-gitcl`, for reading git state) is compiled for the build machine
//! and discarded.
//!
//! ```no_run
//! fn main() {
//!     // "" for no features tag. 5 is the widest hash that fits EVERY binary
//!     // in this repo with a dirty tree — see the budget below, which is
//!     // tighter than m5stack-core's.
//!     korvo1_bsp_build::emit_identity_env("", 5);
//! }
//! ```
//!
//! # The 31-byte budget, which is tight here
//!
//! `app_desc!()` under `identity` joins `CARGO_PKG_NAME`, `CARGO_BIN_NAME` and
//! this crate's output with `/`, and const-asserts the result into
//! `EspAppDesc::version`, which holds 31 bytes. `korvo1-bsp` is a long package
//! name, so what is left is smaller than you might expect — and **a dirty tree
//! costs one more character than the hash width**, which is the part that is
//! easy to get wrong:
//!
//! | binary          | used | left | widest `hash_len` (dirty) |
//! |-----------------|------|------|---------------------------|
//! | `lvgl_input`    | 22   | 9    | 8                         |
//! | `rgb_scanout`   | 23   | 8    | 7                         |
//! | `ppa_compose`   | 23   | 8    | 7                         |
//! | `console_flood` | 25   | 6    | 5                         |
//! | `console_panic` | 25   | 6    | 5                         |
//!
//! Hence 5 as the recommendation: it is the only width that fits all of them
//! once the tree is dirty, which is the state a bench build is usually in. A
//! features tag takes its room from the hash.
//!
//! Overrunning is a **compile error** where `app_desc!()` expands, naming the
//! limit — not a silent truncation here. `app_desc!("<prefix>")` takes a
//! literal in place of `<pkg>/<bin>` if you need the room back; at 31 bytes a
//! prefix of `k1` buys back 21 characters.
//!
//! The git state read is that of the repository containing the **calling**
//! crate: `git` resolves upward from the build script's own directory. It never
//! touches `korvo1-bsp`'s tree — the content stays the consumer's, and the BSP
//! owns only the mechanism that reads it back.

// The doc example keeps its `fn main()` deliberately: what it documents is a
// `build.rs`, and a build script IS its `main`.
#![allow(clippy::needless_doctest_main, reason = "the example is a build script; its main is the subject")]

use vergen_gitcl::{Emitter, GitclBuilder};

/// The narrowest abbreviation this will produce.
///
/// Four, matching what `git rev-parse --short` enforces, because a shorter
/// "hash" identifies nothing and silently honouring a request for one would be
/// worse than clamping it.
const MIN_HASH_LEN: usize = 4;

/// A full `sha1`, for bounding a request that asks for more than exists.
const SHA_LEN: usize = 40;

/// Sets `cargo:rustc-env=KORVO1_BSP_BUILD_MARK=<mark>` from `features` and the
/// calling crate's own git state: `<features>/<hash><dirty>`, or just
/// `<hash><dirty>` when `features` is `""` — an abbreviated commit hash
/// **exactly** `hash_len` hex characters wide (clamped to a floor of 4), plus a
/// trailing `+` if the working tree has uncommitted or untracked changes.
///
/// **Exactly**, which `git rev-parse --short` does not guarantee: `--short=<n>`
/// treats `n` as a minimum and lengthens the prefix when it would be ambiguous
/// in that repository. A fixed width is what the 31-byte budget needs — a hash
/// that quietly grew as the repository aged would turn into a compile error in
/// somebody else's crate, at a width they had already tested. The cost is that
/// a prefix is no longer guaranteed unique, which is acceptable because a mark
/// is provenance for a person; `korvo1-hil` compares the ELF's full `sha256`,
/// not this.
///
/// `features` is never inspected or validated — pass whatever short tag is
/// meaningful to you, or `""`. This crate cannot know which of your Cargo
/// features are identity-relevant, so it does not guess.
///
/// Never fails the build: falls back to `"unknown"` for the commit if `git`
/// is not on `PATH`, the crate is not a git checkout (a source tarball), or
/// `git` errors for any other reason. A build that cannot name its commit is
/// still a build worth producing; it just says so.
pub fn emit_identity_env(features: &str, hash_len: usize) {
    let commit = git_mark(hash_len).unwrap_or_else(|| "unknown".to_string());
    let mark = join_mark(features, &commit);
    println!("cargo:rustc-env=KORVO1_BSP_BUILD_MARK={mark}");
}

fn join_mark(features: &str, commit: &str) -> String {
    if features.is_empty() { commit.to_string() } else { format!("{features}/{commit}") }
}

/// Ask `vergen` for this build's git state, and abbreviate it.
///
/// `emit_and_set` does two wanted things at once: it prints the `cargo:`
/// instructions — including the `rerun-if-changed` paths that are the reason
/// this crate does not drive `git` itself — and sets the values in this process
/// so the mark can be composed from them.
///
/// `None` — and therefore a mark of `unknown` — whenever the state cannot be
/// established, rather than a failed build.
fn git_mark(hash_len: usize) -> Option<String> {
    let gitcl = GitclBuilder::default()
        // false = the FULL sha; the abbreviation happens in `abbreviate`, to a
        // width that is exact rather than a minimum.
        .sha(false)
        // true = count untracked files as dirty. Changing this would silently
        // redefine what a trailing `+` means.
        .dirty(true)
        .build()
        .ok()?;
    Emitter::default().add_instructions(&gitcl).ok()?.emit_and_set().ok()?;

    let sha = std::env::var("VERGEN_GIT_SHA").ok()?;
    let dirty = std::env::var("VERGEN_GIT_DIRTY").is_ok_and(|d| d == "true");
    abbreviate(&sha, hash_len, dirty)
}

/// `<hash><dirty>` — the commit half of a mark.
///
/// Returns `None` for anything that is not a hash, which is how `vergen`'s
/// `VERGEN_IDEMPOTENT_OUTPUT` placeholder (emitted when it cannot determine a
/// value) is kept out of a firmware's identity instead of being baked in as
/// though it meant something.
fn abbreviate(sha: &str, hash_len: usize, dirty: bool) -> Option<String> {
    if sha.is_empty() || !sha.chars().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let width = hash_len.clamp(MIN_HASH_LEN, SHA_LEN);
    let short: String = sha.chars().take(width).collect();
    Some(if dirty { format!("{short}+") } else { short })
}

/// The mark is composed from two pure functions so it can be tested without a
/// git checkout and, more importantly, **without calling `vergen`**.
///
/// `emit_and_set` sets process environment variables. `std::env::set_var` is
/// unsound while other threads run and cargo's test harness is multi-threaded
/// by default, so a test that exercised the `vergen` call directly would be
/// introducing a data race to check a wiring detail. The wiring is verified
/// where it actually runs instead: by building a consumer with `identity` on
/// and reading the mark back off the board's own identity line.
#[cfg(test)]
mod tests {
    use super::{MIN_HASH_LEN, SHA_LEN, abbreviate, join_mark};

    /// A real commit hash, so the width arithmetic is exercised against the
    /// length these actually are.
    const SHA: &str = "0f63a49263039a4b1c2d3e4f5a6b7c8d9e0f1a2b";

    #[test]
    fn no_features_is_just_the_commit() {
        assert_eq!(join_mark("", "0f63a4+"), "0f63a4+");
    }

    #[test]
    fn features_prefix_the_commit() {
        assert_eq!(join_mark("ppa", "0f63a4+"), "ppa/0f63a4+");
    }

    /// The property `--short` does NOT give: the width asked for is the width
    /// produced, so a caller's 31-byte budget cannot be spent by a repository
    /// growing an ambiguous prefix.
    #[test]
    fn the_width_asked_for_is_the_width_produced() {
        for hash_len in [4, 6, 8, 12, 16, 40] {
            let mark = abbreviate(SHA, hash_len, false).expect("a hex sha abbreviates");
            assert_eq!(mark.len(), hash_len, "hash_len={hash_len} produced {mark:?}");
            assert!(SHA.starts_with(&mark), "must be a PREFIX of the real hash: {mark:?}");
        }
    }

    /// Below git's floor the result is clamped rather than silently honoured.
    #[test]
    fn an_absurdly_short_request_is_clamped_to_the_git_floor() {
        for hash_len in [0, 1, 3] {
            assert_eq!(abbreviate(SHA, hash_len, false).expect("abbreviates").len(), MIN_HASH_LEN);
        }
    }

    /// Asking for more than a sha1 has yields the whole thing, not padding.
    #[test]
    fn a_request_longer_than_the_hash_is_bounded_by_it() {
        assert_eq!(abbreviate(SHA, 1000, false).expect("abbreviates"), SHA);
        assert_eq!(SHA.len(), SHA_LEN, "the fixture must be a real sha1 width");
    }

    #[test]
    fn a_dirty_tree_is_marked_and_does_not_eat_a_hash_character() {
        let mark = abbreviate(SHA, 6, true).expect("abbreviates");
        assert_eq!(mark, "0f63a4+");
        assert_eq!(mark.trim_end_matches('+').len(), 6, "the + is extra, not part of the width");
    }

    /// The width this crate recommends must actually fit EVERY binary in the
    /// repo with a dirty tree — otherwise the recommendation is a compile error
    /// waiting for whoever follows it.
    ///
    /// It caught exactly that: the docs first said 6, forgetting that the `+`
    /// costs a character the hash width does not account for, which overran
    /// `console_flood` by one byte.
    #[test]
    fn the_documented_default_fits_every_binary_in_this_repo() {
        const RECOMMENDED: usize = 5;
        let mark = abbreviate(SHA, RECOMMENDED, true).expect("abbreviates");
        for bin in ["lvgl_input", "rgb_scanout", "ppa_compose", "console_flood", "console_panic"] {
            let joined = format!("korvo1-bsp/{bin}/{mark}");
            assert!(joined.len() <= 31, "{joined} is {} bytes, over EspAppDesc::version's 31", joined.len());
        }
    }

    /// …and the per-binary widths the table quotes are the real ceilings: one
    /// wider must NOT fit, or the table is advice rather than arithmetic.
    #[test]
    fn the_quoted_ceilings_are_actually_ceilings() {
        for (bin, widest) in [("lvgl_input", 8usize), ("rgb_scanout", 7), ("console_flood", 5)] {
            let fits = format!("korvo1-bsp/{bin}/{}", abbreviate(SHA, widest, true).expect("abbreviates"));
            assert!(fits.len() <= 31, "{bin}: {widest} should fit, {fits} is {}", fits.len());
            let over = format!("korvo1-bsp/{bin}/{}", abbreviate(SHA, widest + 1, true).expect("abbreviates"));
            assert!(over.len() > 31, "{bin}: {} should NOT fit but {over} is {}", widest + 1, over.len());
        }
    }

    /// THE guard that keeps a non-answer out of a firmware's identity. vergen
    /// emits `VERGEN_IDEMPOTENT_OUTPUT` when it cannot determine a value;
    /// baking that in would produce a build that confidently names itself
    /// something meaningless, which is worse than admitting `unknown`.
    #[test]
    fn a_placeholder_or_junk_is_refused_rather_than_abbreviated() {
        assert_eq!(abbreviate("VERGEN_IDEMPOTENT_OUTPUT", 6, false), None);
        assert_eq!(abbreviate("", 6, false), None);
        assert_eq!(abbreviate("not-a-hash", 6, false), None);
    }
}
