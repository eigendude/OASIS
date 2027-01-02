################################################################################
#
#  Copyright (C) 2026-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Test the Station startup boundary without opening or rebinding hardware."""

import os
import unittest
from pathlib import Path
from unittest.mock import call
from unittest.mock import patch

import boot


class BootTest(unittest.TestCase):
    def test_only_first_empty_start_can_rebind(self) -> None:
        with (
            patch.dict(os.environ, OASIS_UNO=str(boot.UNO)),
            patch("platform.node", return_value="station"),
            patch.object(Path, "read_text", return_value="0::/" + boot.UNIT),
            patch("subprocess.check_output") as query,
            patch.object(Path, "touch") as claim,
            patch.object(boot, "suppress_dtr", side_effect=OSError) as bind,
            patch("os.open") as port,
        ):
            query.return_value = b"1\n"
            boot.boot()
            query.side_effect = [b"0", b"running"]
            with self.assertRaisesRegex(RuntimeError, "outside system startup"):
                boot.boot()
            claim.assert_not_called()
            bind.assert_not_called()

            # A failed preparation cannot fall through to an ordinary open.
            # Even during startup, a second invocation cannot repeat the bind
            with patch.object(Path, "lstat"):
                query.side_effect = [b"0", b"starting"]
                with self.assertRaisesRegex(RuntimeError, "interrupted Station"):
                    boot.boot()
            claim.assert_not_called()
            bind.assert_not_called()
            port.assert_not_called()
            query.side_effect = [b"0", b"starting"] * 2
            claim.side_effect = [None, FileExistsError]
            with self.assertRaises(OSError):
                boot.boot()
            with self.assertRaises(FileExistsError):
                boot.boot()
            bind.assert_called_once()
            port.assert_not_called()

    def test_falcon_only_opens_once_at_boot(self) -> None:
        with (
            patch.dict(os.environ, OASIS_UNO=str(boot.FALCON)),
            patch("platform.node", return_value="falcon"),
            patch.object(Path, "read_text", return_value="0::/" + boot.FALCON_UNIT),
            patch("subprocess.check_output") as query,
            patch.object(Path, "touch") as claim,
            patch.object(boot, "suppress_dtr") as bind,
            patch.object(boot, "device") as device,
            patch("os.initgroups"),
            patch("os.setgid"),
            patch("os.setuid"),
            patch("pwd.getpwnam") as user,
            patch("os.open", side_effect=OSError) as port,
        ):
            user.return_value.pw_dir = "/home/ubuntu"
            query.side_effect = [b"1", b"0", b"running", b"0", b"starting"]
            boot.boot()
            with self.assertRaisesRegex(RuntimeError, "outside system startup"):
                boot.boot()
            port.assert_not_called()
            with self.assertRaises(OSError):
                boot.boot()
            port.assert_called_once()
            self.assertEqual(port.call_args.args[0], boot.FALCON)
            device.assert_called_once_with(boot.FALCON)
            claim.assert_called_once()
            bind.assert_not_called()

    def test_driver_guard_and_cleanup(self) -> None:
        with (
            patch.object(boot, "device", return_value=Path("uno")),
            patch("platform.release", return_value="6.8.0-1068-raspi"),
            patch.object(Path, "read_text", return_value="unknown") as read,
            patch.object(Path, "write_text", autospec=True) as write,
            patch("subprocess.run", side_effect=TimeoutError),
        ):
            with self.assertRaisesRegex(RuntimeError, "unverified"):
                boot.suppress_dtr()
            write.assert_not_called()
            read.side_effect = ["BD9A02C3E1445C3C6D82783", ""]
            with self.assertRaises(TimeoutError):
                boot.suppress_dtr()
            self.assertEqual(
                write.call_args_list,
                [
                    call(boot.ACM / "new_id", "2341 0043 02 20df 0001"),
                    call(boot.ACM / "unbind", "uno"),
                    call(boot.ACM / "remove_id", "2341 0043"),
                ],
            )
