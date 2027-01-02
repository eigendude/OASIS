#!/bin/bash
# Copyright (C) 2026-2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Station entry point for a single sealed outage. Never take the tty lock on
# the client or export a session-scoped capability to the service manager.
set -euo pipefail
umask 077
scripts=$(cd "$(dirname "$0")" && pwd -P)
usage() {
  echo "Usage: $0 {install|uninstall|recover} ID KIT_SHA GUARD_SHA [SCOPE] | status ID" >&2
  exit 2
}
[[ $# -ge 2 && $2 =~ ^[a-f0-9]{32}$ ]] || usage
case "$1" in
  status)
    [[ $# == 2 ]] || usage
    exec /bin/bash "$scripts/transaction.sh" status "$2" ;;
  install|uninstall|recover) ;;
  *) usage ;;
esac
[[ $# == 4 || $# == 5 ]] || usage
scope=${5:-all}
job=$HOME/.local/state/oasis/2l27/$2
[[ $(cat "$job/guard/action") == "$1" && $(cat "$job/guard/scope") == "$scope" ]]
cmp "$scripts/transaction.sh" "$job/guard/transaction.sh"
cmp "$scripts/guardian.sh" "$job/guard/entry.sh"
cmp "$scripts/outage.sh" "$job/kit/outage.sh"
exec /bin/bash "$scripts/transaction.sh" start "$2" "$scope" "$3" "$4"
