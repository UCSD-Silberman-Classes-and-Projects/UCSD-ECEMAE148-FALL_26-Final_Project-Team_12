"""Small, comment-preserving updates to ROS parameter YAML files."""
from __future__ import annotations

import re
from pathlib import Path
from typing import Mapping, Union


def _format_value(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(_format_value(item) for item in value) + "]"
    if isinstance(value, float):
        return f"{value:.4f}"
    return str(value)


def update_ros_parameters_file(path: Union[Path, str], node_name: str, values: Mapping[str, object]) -> None:
    """Update existing keys in one ROS node section without rewriting other YAML or comments."""
    path = Path(path)
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    headers = [i for i, line in enumerate(lines) if line == f"{node_name}:"]
    if len(headers) != 1:
        raise ValueError(f"expected one {node_name!r} section in {path}, found {len(headers)}")

    section_start = headers[0]
    section_end = next(
        (i for i in range(section_start + 1, len(lines))
         if lines[i] and not lines[i][0].isspace() and not lines[i].startswith("#")),
        len(lines),
    )
    parameter_section = next(
        (i for i in range(section_start + 1, section_end) if lines[i] == "  ros__parameters:"),
        None,
    )
    if parameter_section is None:
        raise ValueError(f"missing ros__parameters section for {node_name!r} in {path}")

    updated = list(lines)
    for key, value in values.items():
        pattern = re.compile(rf"^    {re.escape(key)}:\s*")
        matches = [i for i in range(parameter_section + 1, section_end) if pattern.match(lines[i])]
        if len(matches) != 1:
            raise ValueError(
                f"expected one {key!r} parameter in {node_name!r} section of {path}, found {len(matches)}"
            )
        index = matches[0]
        prefix, remainder = lines[index].split(":", 1)
        comment_at = remainder.find(" #")
        comment = remainder[comment_at:] if comment_at >= 0 else ""
        updated[index] = f"{prefix}: {_format_value(value)}{comment}"

    newline = "\r\n" if "\r\n" in text else "\n"
    result = newline.join(updated)
    if text.endswith(("\n", "\r")):
        result += newline
    with path.open("w", encoding="utf-8", newline="") as config_file:
        config_file.write(result)
