################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

# BSS interface name and association query error (empty on success)
string name
string error

# Number of associated clients, valid only if error is empty. Zero is valid.
uint32 associated_clients

# One record per associated MAC, including failed station queries
WifiClient[] clients
