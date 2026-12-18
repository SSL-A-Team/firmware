//! Embed the git hashes of the firmware repo and its submodules for the radio
//! hello packet. The software's radio bridge rejects robots whose
//! software-communication hash differs from its own.

use std::path::{Path, PathBuf};
use std::process::Command;

fn git(dir: &Path, args: &[&str]) -> Option<String> {
    Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
}

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for (prefix, dir) in [
        ("GIT_FIRMWARE", root.clone()),
        ("GIT_CONTROLS", root.join("controls")),
        ("GIT_COMS", root.join("software-communication")),
    ] {
        let hash = git(&dir, &["rev-parse", "HEAD"]).unwrap_or_else(|| "0".repeat(40));
        let dirty = git(&dir, &["status", "--porcelain", "--untracked-files=no"])
            .is_some_and(|s| !s.is_empty());
        println!("cargo:rustc-env={prefix}_HASH={hash}");
        println!("cargo:rustc-env={prefix}_DIRTY={}", dirty as u8);
        // Rebuild when the checked out commit changes (works in worktrees and
        // submodules, where .git is a file).
        if let Some(head) = git(&dir, &["rev-parse", "--path-format=absolute", "--git-path", "HEAD"]) {
            println!("cargo:rerun-if-changed={}", PathBuf::from(head).display());
        }
    }
}
