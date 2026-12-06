"""CPU time per stack node from /proc (Linux only; live runs only)."""

import os
from pathlib import Path

from delivery_bot_bringup.stack import NODES


def _node_name(args: list[str]) -> str | None:
    """Stack node name of a process command line, or None if it isn't a stack executable."""
    for node in NODES:
        suffix = f'/lib/{node.package}/{node.executable}'
        if any(a.endswith(suffix) for a in args):
            for a in args:
                if a.startswith('__node:='):
                    return a.split(':=', 1)[1]
            return node.name
    return None


def cpu_seconds(proc: Path = Path('/proc')) -> dict[str, float] | None:
    """utime + stime (s) per running stack node; None where /proc doesn't exist."""
    if not proc.is_dir():
        return None
    tick = os.sysconf('SC_CLK_TCK')
    out: dict[str, float] = {}
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            args = (entry / 'cmdline').read_bytes().split(b'\0')
            name = _node_name([a.decode(errors='replace') for a in args if a])
            if name is None:
                continue
            stat = (entry / 'stat').read_text()
        except OSError:
            continue  # the process ended meanwhile
        fields = stat[stat.rindex(')') + 2:].split()  # after "pid (comm) "
        utime, stime = int(fields[11]), int(fields[12])  # fields 14 and 15 of proc_pid_stat(5)
        out[name] = out.get(name, 0.0) + (utime + stime) / tick
    return out
