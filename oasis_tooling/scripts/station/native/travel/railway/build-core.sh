#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
set -eu
src=$1
out=$2
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$out"
for name in fit fill ../worker/heads ../worker/mailbox;do
  "${CROSS_CXX:-/opt/homebrew/opt/llvm/bin/clang++}" --target=aarch64-linux-gnu -mcpu=cortex-a72 -std=c++17 -ffreestanding -nostdinc -fPIC -O3 -fno-rtti -fno-exceptions -fno-stack-protector -ffp-contract=off -fno-math-errno -c "$src/$name.cpp" -o "$tmp/${name##*/}.o"
done
"$ND/bin/ld.lld" -z defs -z now -z relro -z noexecstack --build-id=sha1 -shared "$tmp"/*.o -o "$out/libstation_fit.so"
"$ND/bin/llvm-readelf" -h -d --dyn-syms "$out/libstation_fit.so"
