#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Stage a standalone Mac console. Activation is separate from staging.
set -euo pipefail
[[ ( $# == 1 || $# == 2 ) && $1 == /* && ! -e $1 ]]
here=$(cd "$(dirname "$0")" && pwd)
src="$here/../../../oasis_control/oasis_control/cli/attend.py"
mkdir -m 700 "$1"
cp "$src" "$1/attend.py"
cp "$(dirname "$src")/campaign.py" "$1/campaign.py"
files=(train attend.py campaign.py)
# Keep ROS and DDS entirely outside the standalone control client
base=$(cd "$(dirname "$src")/.." && pwd)
for file in __init__.py train/__init__.py nodes/__init__.py \
    train/contact.json train/stop_location.py nodes/drive_location.py \
    cli/record_v3.py nodes/v3_relay.py; do
  relative="observer/oasis_control/$file"
  mkdir -p "$1/$(dirname "$relative")"
  cp "$base/$file" "$1/$relative"
  files+=("$relative")
done
printf '#!/bin/bash\nset -e\nhere=%q\nscripts=%q\n' "$1" "$(cd "$here/.." && pwd)" >"$1/optical"
cat >>"$1/optical" <<'EOF'
if [[ -n "${OASIS_TRAIN_ROS_SETUP:-}" ]]; then
  source "$OASIS_TRAIN_ROS_SETUP" >&2
else
  source "$scripts/env_oasis.sh" >&2
  set +u
  source "$OASIS_INSTALL_DIRECTORY/setup.bash" >&2
fi
cd "$here/observer"
export OASIS_SKIP_NETWORK_READY_CHECK=1
exec python3 -B -m oasis_drivers.launch.fastdds python3 -B -m oasis_control.nodes.drive_location "$@"
EOF
chmod 755 "$1/optical"
files+=(optical)
if [[ $# == 2 ]]; then
  mkdir "$1/train-tools"
  cp "$2/train/fleet.py" "$1/train-tools/fleet.py"
  cp "$2/agent-run.sh" "$1/agent-run.sh"
  files+=(train-tools/fleet.py agent-run.sh)
fi
printf '#!/bin/bash\nset -eu\nhere=%q\n' "$1" >"$1/train"
cat >>"$1/train" <<'EOF'
exec "$HOME/.local/bin/oasis-agent-run" --emoji 🚉 --label Station \
  python3 -IBS "$here/attend.py" "$@"
EOF
chmod 755 "$1/train"
(cd "$1"; shasum -a 256 "${files[@]}" >SHA256SUMS)
