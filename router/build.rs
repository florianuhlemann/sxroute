//! The version a binary reports: the plain number for a release or a source package, with the git state otherwise
//! (`0.5.0+1a2b3c4-dirty`), so that a result can be traced to the code that made it. Needs no git to build.

use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).output().ok()?;
    o.status.success().then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
}

fn main() {
    let version = std::env::var("CARGO_PKG_VERSION").unwrap();
    let mut full = version.clone();
    // only when these sources are what git tracks (not a package unpacked inside some other repository)
    if git(&["ls-files", "--error-unmatch", "Cargo.toml"]).is_some() {
        let dirty = git(&["status", "--porcelain", "--untracked-files=no", "--", "."]).is_some_and(|s| !s.is_empty());
        let released = git(&["tag", "--points-at", "HEAD"]).is_some_and(|t| t.lines().any(|x| x == format!("v{version}")));
        if let (false, Some(rev)) = (released && !dirty, git(&["rev-parse", "--short", "HEAD"])) {
            full = format!("{version}+{rev}{}", if dirty { "-dirty" } else { "" });
        }
        for f in ["HEAD", "index", "refs/tags", "logs/HEAD"] {
            if let Some(p) = git(&["rev-parse", "--git-path", f]).filter(|p| std::path::Path::new(p).exists()) {
                println!("cargo:rerun-if-changed={p}");
            }
        }
    }
    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=Cargo.toml");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rustc-env=SXROUTE_VERSION={full}");
}
