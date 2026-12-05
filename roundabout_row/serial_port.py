"""Resolve the USB serial devices used by the RoboCar hardware."""

import glob
import os


_ROLE_TOKENS = {
    "lidar": ("ld06", "ldlidar", "ldrobot"),
    "vesc": ("vesc", "bldc", "stm32"),
}
_PREFERRED_TTY_PREFIX = {
    "lidar": "ttyUSB",
    "vesc": "ttyACM",
}


def resolve_serial_port(role, requested="auto", dev_root="/dev"):
    """Return a stable device path, failing rather than guessing if ambiguous."""
    if role not in _ROLE_TOKENS:
        raise ValueError("role must be 'lidar' or 'vesc'")

    requested = requested.strip()
    if requested and requested.lower() != "auto":
        if not os.path.exists(requested):
            raise RuntimeError("Requested {} port does not exist: {}".format(role, requested))
        return requested

    candidates = {}
    for path in glob.glob(os.path.join(dev_root, "ttyUSB*")) + glob.glob(os.path.join(dev_root, "ttyACM*")):
        candidates[os.path.realpath(path)] = [path]

    by_id_dir = os.path.join(dev_root, "serial", "by-id")
    for alias in glob.glob(os.path.join(by_id_dir, "*")):
        resolved = os.path.realpath(alias)
        if resolved in candidates:
            candidates[resolved].append(alias)

    if not candidates:
        raise RuntimeError(
            "No USB serial devices found for {} under {}. Connect the device or set its port explicitly."
            .format(role, dev_root)
        )

    tokens = _ROLE_TOKENS[role]
    named = [
        device
        for device, paths in candidates.items()
        if any(token in os.path.basename(path).lower() for path in paths for token in tokens)
    ]
    if len(named) == 1:
        return _stable_path(candidates[named[0]])
    if len(named) > 1:
        raise _ambiguous_error(role, candidates, named)

    preferred_prefix = _PREFERRED_TTY_PREFIX[role]
    preferred = [
        device
        for device, paths in candidates.items()
        if any(os.path.basename(os.path.realpath(path)).startswith(preferred_prefix) for path in paths)
    ]
    if len(preferred) == 1:
        return _stable_path(candidates[preferred[0]])
    if len(preferred) > 1:
        raise _ambiguous_error(role, candidates, preferred)
    if len(candidates) == 1:
        return _stable_path(next(iter(candidates.values())))

    raise _ambiguous_error(role, candidates, list(candidates))


def _stable_path(paths):
    aliases = [path for path in paths if os.path.dirname(path).endswith(os.path.join("serial", "by-id"))]
    return sorted(aliases or paths)[0]


def _ambiguous_error(role, candidates, matches):
    paths = sorted(path for device in matches for path in candidates[device])
    return RuntimeError(
        "Could not uniquely identify the {} USB port (candidates: {}). "
        "Set the {}_port launch argument to the correct /dev path."
        .format(role, ", ".join(paths), role)
    )
