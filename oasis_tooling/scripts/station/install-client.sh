#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Stage a standalone Mac console. Activation is separate from staging.
set -euo pipefail
[[ $# == 1 && $1 == /* && ! -e $1 ]]
here=$(cd "$(dirname "$0")" && pwd)
src="$here/../../../oasis_control/oasis_control/cli/attend.py"
mkdir -m 700 "$1"
cp "$src" "$1/attend.py"
printf '#!/bin/bash\nset -eu\nhere=%q\n' "$1" >"$1/train"
cat >>"$1/train" <<'EOF'
exec "$HOME/.local/bin/oasis-agent-run" --emoji 🚉 --label Station \
  python3 -IBS "$here/attend.py" "$@"
EOF
chmod 755 "$1/train"
(cd "$1"; shasum -a 256 train attend.py >SHA256SUMS)
