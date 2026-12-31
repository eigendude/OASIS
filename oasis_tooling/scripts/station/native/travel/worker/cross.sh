#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# External cross build. No Linux VM, sysroot, runtime or C++ library needed.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=$1
mkdir -p "$out"
for unit in mailbox heads; do
  "${CLANGXX:-clang++}" --target=aarch64-linux-gnu -mcpu=cortex-a72 \
    -std=c++17 -O3 -Wall -Wextra -Werror -ffreestanding -fno-exceptions \
    -fno-rtti -ffp-contract=off -fno-math-errno -fno-stack-protector \
    -fPIC -nostdinc -c "$here/$unit.cpp" -o "$out/$unit.o"
done
"${LLD:-ld.lld}" -shared -z defs -z relro -z now -soname libstation_worker.so \
  "$out/mailbox.o" "$out/heads.o" -o "$out/libstation_worker.so"
