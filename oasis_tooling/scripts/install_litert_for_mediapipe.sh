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

# Match the LiteRT revision in MediaPipe's WORKSPACE. The source archive
# contains Git LFS pointers for the GPU plugins. Verify the object ID
# before replacing a working installation.
litert_commit="e12b78b3e474e4e6f35cb9d15258d3f4b6d9c765"

case "$(uname -s)-$(uname -m)" in
  Darwin-arm64)
    platform="macos_arm64"
    library="libLiteRtMetalAccelerator.dylib"
    digest="ae0d4d300aacf702deb1fa0f9e02bf7afda42baeff51490e134bec9bf83f8fbc"
    checksum=(shasum -a 256)
    ;;
  Linux-x86_64)
    platform="linux_x86_64"
    library="libLiteRtWebGpuAccelerator.so"
    digest="c4343e7fa26a382432a48add27339f7a4b5d30502b3cca65a474bf6bcfc22d1e"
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
