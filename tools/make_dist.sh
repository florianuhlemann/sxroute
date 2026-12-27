#!/bin/bash
# Pack sxroute for hand-over: sources, adapter, docs and a binary for this machine -> build/dist/sxroute-<ver>.zip
# usage: bash tools/make_dist.sh
set -euo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"
VER=$(grep -m1 '^version' "$R/router/Cargo.toml" | cut -d'"' -f2)
OUT="$R/build/dist"
PKG="$OUT/sxroute-$VER"
rm -rf "$PKG" "$OUT/sxroute-$VER.zip"
mkdir -p "$PKG/router/src" "$PKG/router/tests" "$PKG/kicad/tests" "$PKG/bench" "$PKG/tools" "$PKG/bin"
cp "$R/router/Cargo.toml" "$R/router/Cargo.lock" "$R/router/build.rs" "$R/router/rustfmt.toml" "$PKG/router/"
cp "$R"/router/src/*.rs "$PKG/router/src/"
cp "$R"/router/tests/*.py "$PKG/router/tests/"
cp "$R"/kicad/*.py "$R/kicad/router.default.json" "$PKG/kicad/"
cp "$R"/kicad/tests/*.py "$PKG/kicad/tests/"
cp "$R"/bench/*.py "$PKG/bench/"
cp "$R"/tools/* "$PKG/tools/"
cp "$R/README.md" "$R/CHANGELOG.md" "$R/CONTRIBUTING.md" "$R/LICENSE" "$PKG/"
# build paths out of the binary (panic messages would carry the home directory)
(cd "$R/router" && RUSTFLAGS="--remap-path-prefix=$HOME=/build" cargo build --release --locked --quiet --target-dir "$R/build/dist-target")
cp "$R/build/dist-target/release/sxroute" "$PKG/bin/sxroute-$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m)"
# the licences of what is compiled into the binary have to go along with it
python3 "$R/tools/third_party.py" > "$PKG/THIRD-PARTY-LICENSES.txt"
# no home directory or user name in the package, text files and binary
if grep -rlaF -e "$HOME" -e "$(id -un)" "$PKG"; then echo "personal data found above, not packed"; exit 1; fi
(cd "$OUT" && zip -qr "sxroute-$VER.zip" "sxroute-$VER")
echo "$OUT/sxroute-$VER.zip ($(du -h "$OUT/sxroute-$VER.zip" | cut -f1))"
