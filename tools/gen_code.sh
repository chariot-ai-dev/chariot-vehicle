#!/usr/bin/env bash
# gen_code.sh: the code artheia generates from system/vehicle/package.art (src/lib, proto/system/vehicle).
#   tools/gen_code.sh <chariot-contracts checkout> [--check]
# The generated files are tracked: consumers fetch this repository at a commit and cannot run code generation.
# --check: regenerate in a clean export of HEAD and compare the whole trees (CI). Needs `artheia` on the PATH
# (ARTHEIA overrides the command). The imported packages (system.contracts, system.mavlink, system.signals,
# system.drive) are
# links into the chariot-contracts checkout, for this step only.
set -euo pipefail
[ $# -ge 1 ] || { sed -n 2,7p "$0"; exit 2; }
CONTRACTS="$(cd "$1" && pwd)"; CHECK="${2:-}"
PKG="$(cd "$(dirname "$0")/.." && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
if [ "$CHECK" = --check ]; then git -C "$PKG" archive HEAD | tar -x -C "$T"; else cp -r "$PKG/." "$T/"; fi
rm -rf "$T/src/lib" "$T/proto/system/vehicle" "$T/system/contracts" "$T/system/mavlink" "$T/system/signals" "$T/system/drive"
ln -s "$CONTRACTS/system/contracts" "$T/system/contracts"
ln -s "$CONTRACTS/system/mavlink" "$T/system/mavlink"
ln -s "$CONTRACTS/system/signals" "$T/system/signals"
ln -s "$CONTRACTS/system/drive" "$T/system/drive"
# the generator writes workspace-relative labels, so it runs in the root
(cd "$T" && ${ARTHEIA:-artheia} gen-fc-lib system/vehicle/package.art --out src --proto-out proto --ns ara::vehicle)
if [ "$CHECK" = --check ]; then
    diff -r "$T/src" "$PKG/src"; diff -r "$T/proto" "$PKG/proto"; echo "generated code is current"
else
    rm -rf "$PKG/src/lib" "$PKG/proto/system/vehicle"; mkdir -p "$PKG/src" "$PKG/proto/system"
    cp -r "$T/src/lib" "$PKG/src/lib"; cp -r "$T/proto/system/vehicle" "$PKG/proto/system/vehicle"
fi
