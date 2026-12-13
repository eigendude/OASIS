#!/bin/bash
################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

set -euo pipefail

# MediaPipe's pinned LiteRT archive contains Git LFS pointers for the GPU
# plugins. Check the object ID before replacing a working installation.
litert_commit="f3c8f18acbf1563e0f8f91d1d0b69f872d45202b"

case "$(uname -s)-$(uname -m)" in
  Darwin-arm64)
    platform="macos_arm64"
    library="libLiteRtMetalAccelerator.dylib"
    digest="5531feca4ff0e2c67628e09d635a6f79da74534e88b7a3d262efa5dcda59e95d"
    checksum=(shasum -a 256)
    ;;
  Linux-x86_64)
    platform="linux_x86_64"
    library="libLiteRtWebGpuAccelerator.so"
    digest="b67f193ae6eb8ad3a15349f54aba696c97d6f981c92bc2eb1096cbe9e2835b25"
    checksum=(sha256sum)
    ;;
  *) exit 0 ;;
esac

target="$1/${library}"
if [[ -f "${target}" ]] && "${checksum[@]}" --check --status <<<"${digest}  ${target}"; then
  exit 0
fi

echo "Installing ${library}..."
download="$(mktemp "${target}.XXXXXXXX")"
trap 'rm -f -- "${download}"' EXIT
curl -fsSL --retry 3 \
  "https://media.githubusercontent.com/media/google-ai-edge/LiteRT/${litert_commit}/litert/prebuilt/${platform}/${library}" \
  -o "${download}"
"${checksum[@]}" --check <<<"${digest}  ${download}"
chmod 755 "${download}"
mv -f -- "${download}" "${target}"
