"""Impide arrancar una modalidad si ya hay un controlador del robot en marcha."""
from __future__ import annotations

import re
import subprocess
from typing import Iterable, List

PATTERNS = (
    re.compile(r'^\S*ros2_control_node(\s|$)'),          # fake hardware o robot real
    re.compile(r'^(\S*ruby\S*\s+)?(\S*/)?gz sim(\s|$)'),  # Gazebo
)


def controller_processes(command_lines: Iterable[str]) -> List[str]:
    return [c.strip() for c in command_lines if any(p.match(c.strip()) for p in PATTERNS)]


def ensure_no_controller_running(*_args, **_kwargs):
    """Para usar en un OpaqueFunction al comienzo de un launch."""
    listing = subprocess.run(['ps', '-eo', 'args='], capture_output=True, text=True, check=True)
    found = controller_processes(listing.stdout.splitlines())
    if found:
        raise RuntimeError('Ya hay un controlador del robot o un Gazebo en marcha. Ciérrelo antes '
                           'de arrancar esta modalidad:\n  ' + '\n  '.join(f[:120] for f in found))
    return []
