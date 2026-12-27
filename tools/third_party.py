#!/usr/bin/env python3
"""The licences of everything that is compiled into the sxroute binary -> text on stdout. They have to go along with a
binary (tools/make_dist.sh packs them); the source repository holds none of this code.
usage: python3 tools/third_party.py [target triple]   (after a `cargo build`, so that the sources are there)"""
import glob
import json
import os
import subprocess
import sys

ROUTER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "router")


def out(*cmd):
    return subprocess.run(cmd, cwd=ROUTER, check=True, capture_output=True, text=True).stdout


def texts(folder, names):
    found = [f for n in names for f in sorted(glob.glob(os.path.join(folder, n)))]
    if not found:
        sys.exit(f"no licence text in {folder}")
    with open(found[0]) as fh:
        return fh.read().strip()


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else next(ln.split()[1] for ln in out("rustc", "-vV").splitlines() if ln.startswith("host:"))
    meta = json.loads(out("cargo", "metadata", "--format-version", "1", "--locked", "--filter-platform", host))
    pk, nodes = {p["id"]: p for p in meta["packages"]}, {n["id"]: n for n in meta["resolve"]["nodes"]}
    todo, seen = [meta["resolve"]["root"]], set()
    while todo:
        i = todo.pop()
        # derive macros run while compiling, they are not in the binary
        if i not in seen and not any("proc-macro" in t["kind"] for t in pk[i]["targets"]):
            seen.add(i)
            todo += [d["pkg"] for d in nodes[i]["deps"] if any(k["kind"] is None for k in d["dep_kinds"])]
    seen.discard(meta["resolve"]["root"])
    print("Third-party software in the sxroute binary\n")
    print("sxroute itself is under the MIT licence, see LICENSE. The binary also contains the Rust standard library and the")
    print("crates below, all used under the MIT licence.\n")
    for p in sorted((pk[i] for i in seen), key=lambda p: p["name"]):
        if "MIT" not in (p["license"] or ""):
            sys.exit(f"{p['name']}: licence {p['license']}, not covered by this script")
        print("=" * 100 + f"\n{p['name']} {p['version']} ({p['license']}), {p['repository']}\n")
        print(texts(os.path.dirname(p["manifest_path"]), ("LICENSE-MIT*", "LICENSE*")) + "\n")
    print("=" * 100 + f"\nRust standard library, {out('rustc', '--version').strip()} (MIT OR Apache-2.0), https://github.com/rust-lang/rust")
    print("Copyright (c) The Rust Project Contributors. Its own third-party parts are listed at")
    print("https://doc.rust-lang.org/stable/COPYRIGHT-library.html\n")
    doc = os.path.join(out("rustc", "--print", "sysroot").strip(), "share", "doc")
    mit = texts(doc, ("rust/LICENSE-MIT", "rust/licenses/MIT*", "rustfmt/LICENSE-MIT"))
    print("\n".join(ln for ln in mit.splitlines() if "<year>" not in ln))


if __name__ == "__main__":
    main()
