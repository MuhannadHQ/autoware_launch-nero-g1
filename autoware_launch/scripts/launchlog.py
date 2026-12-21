"""Parse a ROS 2 launch.log (or the same lines from `ros2 launch` stdout) into events.

Pure Python, standard library only, no ROS: used by the start check, the mid-run watcher
and the replay over the car's ~/.ros/log/*/launch.log files.

Line shapes (ROS 2 Humble launch / launch_ros, as on nero-jetson):
  <t> [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '<node>' in container '<c>'
  <t> [ERROR] [launch_ros.actions.load_composable_nodes]: Failed to load node '<n>' of type '<T>' in container '<c>': <why>
  <t> [INFO] [<exe>-<k>]: process started with pid [<pid>]
  <t> [ERROR] [<exe>-<k>]: process has died [pid <pid>, exit code <rc>, cmd '<cmd>'].
  <t> [INFO] [<exe>-<k>]: process has finished cleanly [pid <pid>]
  <t> [WARNING] [launch]: user interrupted with ctrl-c (SIGINT)
  <t> [<exe>-<k>] [INFO] [<t2>] [rclcpp]: signal_handler(SIGINT/SIGTERM)       (a node got SIGINT/SIGTERM)
  <t> [INFO] [<exe>-<k>]: sending signal 'SIGINT' to process[<exe>-<k>]
  <t> [INFO] [nero_module_restarter]: respawning '<exe>-<k>'      (launch_restarter.py: a restart of one module)
  <t> [ERROR] [launch]: Caught exception in launch (see debug for traceback): <why>
Stdout lines from the panel have no leading time; parse_line(line, now=...) gives them one.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field

_T = r"(?P<t>\d{9,10}\.\d+) "
_RE = [
    ("loaded", re.compile(
        r"\[launch_ros\.actions\.load_composable_nodes\]: Loaded node '(?P<node>[^']+)' "
        r"in container '(?P<container>[^']+)'")),
    ("load_failed", re.compile(
        r"\[launch_ros\.actions\.load_composable_nodes\]: Failed to load node '(?P<node>[^']+)' "
        r"of type '(?P<type>[^']+)' in container '(?P<container>[^']+)'(?:: (?P<why>.*))?")),
    ("started", re.compile(r"\[INFO\] \[(?P<proc>[^\]\s]+-\d+)\]: process started with pid \[(?P<pid>\d+)\]")),
    ("died", re.compile(
        r"\[ERROR\] \[(?P<proc>[^\]\s]+-\d+)\]: process has died \[pid (?P<pid>\d+), "
        r"exit code (?P<rc>-?\d+), cmd '(?P<cmd>.*?)'\]")),
    ("finished", re.compile(
        r"\[INFO\] \[(?P<proc>[^\]\s]+-\d+)\]: process has finished cleanly \[pid (?P<pid>\d+)\]")),
    ("user_stop", re.compile(r"\[launch\]: user interrupted with ctrl-c \((?P<sig>SIG[A-Z]+)\)")),
    ("signal_sent", re.compile(r"\[(?P<proc>[^\]\s]+-\d+)\]: sending signal '(?P<sig>SIG[A-Z]+)' to process")),
    ("signal_got", re.compile(r"^\S* ?\[(?P<proc>[^\]\s]+-\d+)\] \[[A-Z]+\] \[[\d.]+\] \[rclcpp\]: "
                              r"signal_handler\((?P<sig>[A-Z/]+)\)")),
    ("respawning", re.compile(r"\[nero_module_restarter\]: respawning '(?P<proc>[^']+-\d+)'")),
    ("launch_error", re.compile(r"\[ERROR\] \[launch\]: (?P<why>.*)")),
]
_TIME = re.compile(r"^(?P<t>\d{9,10}\.\d+) ")
# A node's own output line inside launch.log: "<t> [<proc>-<k>] [LEVEL] [<t2>] [<logger>]: text"
_NODE_LINE = re.compile(r"^\d{9,10}\.\d+ \[(?P<proc>[^\]\s]+-\d+)\] ")


@dataclass
class Event:
    kind: str
    t: float
    line_no: int
    fields: dict = field(default_factory=dict)
    line: str = ""
    released: bool = False       # modcheck: a held death that turned out not to belong to a Stop

    def __getitem__(self, k):
        return self.fields.get(k)


def parse_line(line: str, line_no: int = 0, now: float | None = None) -> Event | None:
    """One launch line -> Event, or None for an ordinary node output line."""
    if "launch" not in line and "process" not in line and "signal" not in line and "respawning" not in line:
        return None   # fast path: most lines are node chatter
    m = _TIME.match(line)
    t = float(m.group("t")) if m else (now if now is not None else 0.0)
    for kind, rx in _RE:
        mm = rx.search(line)
        if mm:
            if kind == "launch_error" and ("load_composable_nodes" in line):
                continue
            f = {k: v for k, v in mm.groupdict().items() if k != "t" and v is not None}
            return Event(kind, t, line_no, f, line.rstrip("\n"))
    return None


def line_time(line: str) -> float | None:
    m = _TIME.match(line)
    return float(m.group("t")) if m else None


def cmd_identity(cmd: str) -> dict:
    """From a process cmd line: exe basename, __node, __ns (what names a module across runs)."""
    parts = cmd.split()
    exe = parts[0].rsplit("/", 1)[-1] if parts else ""
    node = ns = ""
    for i, p in enumerate(parts):
        if p.startswith("__node:="):
            node = p.split(":=", 1)[1]
        elif p.startswith("__ns:="):
            ns = p.split(":=", 1)[1]
        elif p == "-r" and i + 1 < len(parts):
            q = parts[i + 1]
            if q.startswith("__node:="):
                node = q.split(":=", 1)[1]
            elif q.startswith("__ns:="):
                ns = q.split(":=", 1)[1]
    if exe in ("python3", "python") and len(parts) > 1:
        exe = parts[1].rsplit("/", 1)[-1]
    return {"exe": exe, "node": node, "ns": ns}


def proc_exe(proc: str) -> str:
    """'component_container_mt-36' -> 'component_container_mt'."""
    return proc.rsplit("-", 1)[0]


def read_events(path, keep_lines: bool = False):
    """All events of one launch.log, plus (first_t, last_t, n_lines) and, if asked, every line."""
    events, lines = [], []
    first_t = last_t = None
    n = 0
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for n, raw in enumerate(f, 1):
            line = raw.replace("\x00", "")
            if keep_lines:
                lines.append(line.rstrip("\n"))
            t = line_time(line)
            if t is not None:
                if first_t is None:
                    first_t = t
                last_t = t if last_t is None or t > last_t else last_t
            ev = parse_line(line, n)
            if ev is not None:
                events.append(ev)
    return events, (first_t, last_t, n), lines
