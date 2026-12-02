################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from oasis_control.input.button_edges import ButtonEdges


def test_down_edges_are_immediate_and_independent() -> None:
    edges: ButtonEdges = ButtonEdges()
    assert edges.pressed("pad", True)
    assert not edges.pressed("pad", True)
    assert not edges.pressed("other", False)
    assert not edges.pressed("pad", True)
    assert not edges.pressed("pad", False)
    assert edges.pressed("pad", True)


def test_reconnect_while_held_rearms_the_button() -> None:
    edges: ButtonEdges = ButtonEdges()
    assert edges.pressed("pad", True)
    edges.keep_connected({"pad"})
    assert not edges.pressed("pad", True)
    edges.keep_connected(set())
    assert edges.pressed("pad", True)
