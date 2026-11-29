//! Embed the git hashes of the firmware repo and its submodules for the radio
//! hello packet. The software's radio bridge rejects robots whose
//! software-communication hash differs from its own.

use std::path::Path;
use std::process::Command;

fn git_info(dir: &Path) -> (String, bool) {
    let hash = Command::new("git")
        .args(["-C", &dir.to_string_lossy(), "rev-parse", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|| "0".repeat(40));
    let dirty = Command::new("git")
        .args(["-C", &dir.to_string_lossy(), "status", "--porcelain", "--untracked-files=no"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .is_some_and(|o| !o.stdout.is_empty());
    (hash, dirty)
}

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for (prefix, dir) in [
        ("GIT_FIRMWARE", root.clone()),
        ("GIT_CONTROLS", root.join("controls")),
        ("GIT_COMS", root.join("software-communication")),
    ] {
        let (hash, dirty) = git_info(&dir);
        println!("cargo:rustc-env={prefix}_HASH={hash}");
        println!("cargo:rustc-env={prefix}_DIRTY={}", dirty as u8);
    }
    println!("cargo:rerun-if-changed=../../.git/HEAD");
    println!("cargo:rerun-if-changed=../../.git/modules/controls/HEAD");
    println!("cargo:rerun-if-changed=../../.git/modules/software-communication/HEAD");
}
