#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Offline only, executed from the private checkout under the local marker.
set -euo pipefail
cd "$(dirname "$0")/../../.."
state="$HOME/.local/state/oasis"
python="${1:-$state/boxcar-optical-v2/env/bin/python}"
v1="$state/2L.17e/transfer/v1"
v2="$state/2L.17e/transfer/v2"
fixture="$state/2L.20/transfer/v1"
verify_manifest() {
    (cd "$1" && printf '%s  SHA256SUMS\n' "$2" | shasum -a 256 -c - && shasum -a 256 -c SHA256SUMS)
}
verify_manifest "$v1" 5ba20112ecc39ff3e8ff34c89e51b40b278ebcbbb1a4e8879c76213f7f81cea5
verify_manifest "$v2" 500456f6731ea2bb2e51a69e0adeb722c79809218e66230a92f5def34b972030
verify_manifest "$fixture" 0a1da292d207a2d76750697bd5788cf0719e1bc5dd28ef8b5df98903f771b132
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
pkg=oasis_perception_py
git archive 8410ed2f7c0634d5ae3f702b1e887c9167441222 "$pkg" oasis_control/oasis_control/train/contact.json oasis_visualization/config/train.yml.gz | tar -xf - -C "$work"
tar -xzf "$v1/oasis-77654ecc8.tar.gz" -C "$work"
for dir in "$pkg"/{oasis_perception,test}/qualification; do
    cp -R "$dir" "$work/$dir"
done
cd "$work"
while read -r mode kind blob name; do
    test "$kind" = blob && test "$(git hash-object "$name")" = "$blob" || exit 1
done < "$v1/git-objects.txt"
export PYTHONPATH="$work/$pkg"
export PYTHONDONTWRITEBYTECODE=1
"$python" "$v2/consume.py" > "$work/expected.json"
cmp "$work/expected.json" "$v2/check.json"
"$python" "$fixture/check.py"
PYTEST_ADDOPTS= "$python" -m pytest -p no:cacheprovider -q -rs --tb=short "$pkg"/test/{qualification,test_world*.py,test_rear_uncertainty.py,test_station_turn.py}
