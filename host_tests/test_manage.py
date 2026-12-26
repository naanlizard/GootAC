"""`manage.py update` against fake units: no network, no PlatformIO, no waiting.

Run from the repository root: python3 -m unittest host_tests/test_manage.py
"""
import os
import shutil
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from click.testing import CliRunner

import manage

OLD, NEW = "aaaaaaaaaaaa", "bbbbbbbbbbbb"
CONFIG = '#define WIFI_SSID "net"\n#define WIFI_PASS "secret"\n#define DEVICE_NAME "Sala"\n'


class FakeUnit:
    def __init__(self, fleet, room, after_flash={}):
        self.fleet, self.room = fleet, room
        self.address = f"unit-{room}"
        self.after_flash = after_flash
        self.version, self.commit = "1.48", OLD
        self.booted_at = fleet.now - 86400
        self.ac, self.paired, self.clients = 1, 1, 2
        self.restarts_at = None
        self.silent = False

    def flash(self, room, version):
        self.room, self.version, self.commit = room, version, NEW
        self.booted_at = self.fleet.now
        for name, value in self.after_flash.items():
            setattr(self, name, self.fleet.now + value if name == "restarts_at" else value)

    def get(self, path):
        if self.restarts_at and self.fleet.now >= self.restarts_at:
            self.booted_at, self.restarts_at = self.restarts_at, None
        if self.silent:
            return None
        if path == "/log":
            return "Connecting to net..."
        commit = f'commit="{self.commit}",' if self.commit else ""
        return (f'# TYPE gootac_info gauge\n'
                f'gootac_info{{version="{self.version}",{commit}device="{self.room}"}} 1\n'
                f'gootac_uptime_seconds {int(self.fleet.now - self.booted_at)}\n'
                f'gootac_free_heap_bytes 21000\n'
                f'gootac_homekit_paired {self.paired}\n'
                f'gootac_homekit_clients {self.clients}\n'
                f'gootac_ac_connected {self.ac}\n')


class Fleet:
    """Three rooms and a clock that only moves when manage.py waits or uploads."""

    def __init__(self, **sala_after_flash):
        self.now = 1000.0
        self.units = [FakeUnit(self, "Bedroom"), FakeUnit(self, "Sala", sala_after_flash),
                      FakeUnit(self, "Suite")]
        self.flashed = []

    def sleep(self, seconds):
        self.now += seconds

    def at(self, address):
        return next(u for u in self.units if u.address == address)

    def pio(self, command, port=None):
        if command == ["upload"]:
            room = manage.get_config_details()["device_name"]
            self.now += 20
            self.at(port).flash(room, "1.49")
            self.flashed.append(room)
        return True

    def discover(self, timeout):
        usb = {"type": "USB/Serial", "name": "CP2102", "address": "/dev/ttyUSB0",
               "version": "Local", "uptime": "-", "rssi": "-"}
        return [{"type": "Network", "name": f"GootAC-{u.room}", "address": u.address,
                 "version": u.version, "uptime": "1d0h", "rssi": "-60"} for u in self.units] + [usb]

    def update(self, *args, answers="", commit=NEW):
        clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.sleep,
                                strftime=lambda fmt: "20260101-000000-")
        with mock.patch.multiple(manage, time=clock, run_pio_command=self.pio,
                                 discover_all_devices=self.discover, git_commit=lambda: commit,
                                 http_get=lambda address, path: self.at(address).get(path)):
            return CliRunner().invoke(manage.cli, ["update", *args], input=answers)


class UpdateTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(folder.name)
        os.mkdir("src")
        self.write_config(CONFIG)
        with open("src/version.h", "w") as f:
            f.write('#define FW_VERSION "1.49"\n')

    def write_config(self, text):
        with open("src/config.h", "w") as f:
            f.write(text)

    def test_healthy_units_are_all_updated_but_never_a_usb_port(self):
        fleet = Fleet()
        result = fleet.update("--all", "--first", "Suite", answers="y\n")
        self.assertEqual(result.exit_code, 0, result.output)
        self.assertEqual(fleet.flashed, ["Suite", "Bedroom", "Sala"])
        self.assertIn("Operate this room in Apple Home now", result.output)
        self.assertIn("(Bedroom, Sala)", result.output)
        self.assertFalse(os.path.exists("update-logs"))

    def test_a_sick_second_unit_stops_the_rollout(self):
        for what, sick in {
            "it does not answer": {"silent": True},
            "it has not restarted": {"booted_at": 0},
            "it runs version 1.48": {"version": "1.48"},
            f"it runs commit {OLD}": {"commit": OLD},
            "it calls itself Office": {"room": "Office"},
            "it has no connection to the AC": {"ac": 0},
            "it is not paired": {"paired": 0},
            "it restarted again": {"restarts_at": 250},
        }.items():
            with self.subTest(what):
                fleet = Fleet(**sick)
                result = fleet.update("--all", "--first", "Bedroom", answers="y\n")
                self.assertEqual(result.exit_code, 1, result.output)
                self.assertEqual(fleet.flashed, ["Bedroom", "Sala"])
                self.assertIn(what, result.output)
                self.assertIn(f"git worktree add --detach ../GootAC-{OLD} {OLD}", result.output)
                self.assertIn("--upload-port unit-Sala", result.output)
                with open("update-logs/20260101-000000-Sala/metrics-before.txt") as f:
                    self.assertIn(OLD, f.read())
                self.assertEqual(manage.get_config_details()["device_name"], "Sala")
                shutil.rmtree("update-logs")

    def test_the_first_unit_must_be_confirmed(self):
        fleet = Fleet()
        result = fleet.update("--all", "--first", "Sala", answers="\n")
        self.assertEqual((result.exit_code, fleet.flashed), (1, ["Sala"]), result.output)
        self.assertEqual(Fleet().update("--all").exit_code, 2)

    def test_lost_apple_home_connection_asks(self):
        for answer, code in (("\n", 1), ("y\n", 0)):
            fleet = Fleet(clients=0)
            result = fleet.update("--ip", "unit-Sala", "--name", "Sala", answers=answer)
            self.assertEqual((result.exit_code, fleet.flashed), (code, ["Sala"]), result.output)

    def test_a_unit_that_fails_the_first_look_is_not_flashed(self):
        for change in ({"room": "Suite"}, {"ac": 0}, {"paired": 0}, {"silent": True}):
            with self.subTest(change):
                fleet = Fleet()
                vars(fleet.units[1]).update(change)
                result = fleet.update("--ip", "unit-Sala", "--name", "Sala")
                self.assertEqual((result.exit_code, fleet.flashed), (1, []), result.output)

    def test_placeholder_wifi_is_refused(self):
        self.write_config(CONFIG.replace('"net"', '"YOUR_SSID"'))
        fleet = Fleet()
        result = fleet.update("--all", "--first", "Sala")
        self.assertEqual((result.exit_code, fleet.flashed), (1, []), result.output)

    def test_finding_no_unit_is_a_failure(self):
        for args in (["--all", "--first", "Sala"], ["--ip", "unit-Sala"]):
            for units in ([], Fleet().units[:1]):
                with self.subTest(args, units=len(units)):
                    fleet = Fleet()
                    fleet.units = units
                    result = fleet.update(*args)
                    self.assertEqual((result.exit_code, fleet.flashed), (1, []), result.output)

    def test_an_unknown_commit_is_refused(self):
        fleet = Fleet()
        result = fleet.update("--ip", "unit-Sala", "--name", "Sala", commit=None)
        self.assertEqual((result.exit_code, fleet.flashed), (1, []), result.output)

    def test_the_way_back_to_firmware_without_a_commit_label(self):
        fleet = Fleet(ac=0)
        fleet.units[1].commit, fleet.units[1].version = None, "1.47"
        result = fleet.update("--ip", "unit-Sala", "--name", "Sala")
        self.assertIn("git worktree add --detach ../GootAC-2658501 2658501", result.output)
        self.assertIn("""'#define FW_VERSION "1.48"'""", result.output)
        self.assertIn("is version 1.47 and did not report its commit", result.output)
