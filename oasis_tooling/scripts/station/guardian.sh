#!/bin/bash
# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Install as guard/entry.sh. PID 1, not the launcher, owns the inverse.
set -euo pipefail
umask 077
[[ $(hostname -s) == station && $(id -un) == ubuntu ]]
id=$1
job=$HOME/.local/state/oasis/2l27/$id
[[ $id =~ ^[a-f0-9]{32}$ && $(pwd -P) == "$job" ]]
grep -Fxq "0::/system.slice/oasis-local-$id.service" /proc/self/cgroup
cmp local-claim ../../station-incomplete
# The manager waits for the independent unit. Originating SSH may vanish.
sudo -n systemd-run --wait --collect --service-type=exec --uid=ubuntu \
  --setenv=HOME=/home/ubuntu --unit="oasis-recovery-$id.service" \
  --property=KillMode=control-group --property=ExitType=cgroup \
  --property=RuntimeMaxSec=295s --property=TimeoutStopSec=8s --property=Restart=no \
  "$HOME/.local/bin/oasis-agent-run" --maintenance --emoji 🚉 \
  --label Station-outage --detach "recover-$id" \
  /bin/bash "$job/kit/outage.sh" guardian "$@"
