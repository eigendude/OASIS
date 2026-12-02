################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

# Exactly the acquisition header of the corresponding packed NV12 image
std_msgs/Header header

# Delivered CoreVideo FourCC, either 420v or 420f
string pixel_format
# Derived from that FourCC, either video or full
string range

# CoreVideo attachment strings, falling back to format description extensions.
# An empty string means absent. Unknown system values are preserved verbatim.
string matrix
string primaries
string transfer
string chroma_top
string chroma_bottom

# Effective BGR conversion matrix (601 or 709), empty when unsupported
string conversion_matrix
# reported, absent, unsupported, or override
string conversion_matrix_source
