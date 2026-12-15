# Majd
"""Verify that password login keeps the credential outside SSH arguments and logs."""

import io
import json
import unittest
from unittest.mock import patch

from aurora.recording.common import STOP_COMMAND
from aurora.robot.orin_connection import orin_command
from aurora.robot.ssh_password import read_password


class OrinPasswordTests(unittest.TestCase):
    def test_password_message_leaves_the_following_stop_command_in_the_pipe(self):
        dummy = "sample password !'ä"
        message = json.dumps({"password": dummy}) + "\n"
        stream = io.BytesIO((message + STOP_COMMAND).encode("utf-8"))
        with (
            patch("aurora.robot.ssh_password.sys.stdin.fileno", return_value=0),
            patch("aurora.robot.ssh_password.os.read", side_effect=lambda _, n: stream.read(n)),
        ):
            self.assertEqual(read_password(), dummy)
        self.assertEqual(stream.read(), STOP_COMMAND.encode("utf-8"))

    def test_password_mode_keeps_strict_host_key_checking(self):
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            regular = orin_command("robot@orin", "status", "can0")
            password = orin_command("robot@orin", "status", "can0", password_auth=True)
        self.assertIn("BatchMode=yes", regular)
        self.assertIn("StrictHostKeyChecking=yes", password)
        self.assertIn("PreferredAuthentications=password", password)
        self.assertIn("NumberOfPasswordPrompts=1", password)

    def test_password_mode_rejects_an_implicit_windows_username(self):
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh") as lookup:
            with self.assertRaisesRegex(ValueError, "username and address"):
                orin_command("192.168.55.1", "status", "can0", password_auth=True)
            lookup.assert_not_called()
            self.assertIn("orin-alias", orin_command("orin-alias", "status", "can0"))
