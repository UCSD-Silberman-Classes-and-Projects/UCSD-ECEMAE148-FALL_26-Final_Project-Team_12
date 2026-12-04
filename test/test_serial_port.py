import os

import pytest

from roundabout_row.serial_port import resolve_serial_port


def test_auto_selects_expected_tty_types(tmp_path):
    (tmp_path / "ttyUSB0").touch()
    (tmp_path / "ttyACM0").touch()

    assert resolve_serial_port("lidar", dev_root=str(tmp_path)) == str(tmp_path / "ttyUSB0")
    assert resolve_serial_port("vesc", dev_root=str(tmp_path)) == str(tmp_path / "ttyACM0")


def test_auto_fails_on_ambiguous_matching_devices(tmp_path):
    (tmp_path / "ttyUSB0").touch()
    (tmp_path / "ttyUSB1").touch()

    with pytest.raises(RuntimeError, match="Could not uniquely identify the lidar"):
        resolve_serial_port("lidar", dev_root=str(tmp_path))


def test_explicit_port_is_used_and_validated(tmp_path):
    port = tmp_path / "custom-serial"
    port.touch()

    assert resolve_serial_port("vesc", str(port), dev_root=str(tmp_path)) == str(port)
    with pytest.raises(RuntimeError, match="does not exist"):
        resolve_serial_port("vesc", str(tmp_path / "missing"), dev_root=str(tmp_path))


def test_by_id_path_is_preferred_when_available(tmp_path, monkeypatch):
    device = tmp_path / "ttyUSB0"
    device.touch()
    by_id = tmp_path / "serial" / "by-id"
    by_id.mkdir(parents=True)
    alias = by_id / "usb-LD06-LiDAR"
    alias.touch()
    realpath = os.path.realpath

    def resolve_alias(path):
        if str(path) == str(alias):
            return str(device)
        return realpath(path)

    monkeypatch.setattr("roundabout_row.serial_port.os.path.realpath", resolve_alias)

    assert resolve_serial_port("lidar", dev_root=str(tmp_path)) == str(alias)
