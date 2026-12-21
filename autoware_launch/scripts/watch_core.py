"""The module watcher's core, with no ROS: tail launch.log, keep a ModuleCheck, decide, capture, write status.

nero_module_watch.py (the rclpy node) feeds it the ROS graph, topic arrivals and the vehicle state, and publishes
what status() returns. Tests drive it with a fake launch.log and a fake clock.
"""
from __future__ import annotations

import collections
import glob
import json
import os
import subprocess
import threading
import time

from launchlog import parse_line, read_events
from modcheck import Expected, ModuleCheck, short

RATE_WINDOW_S = 10.0         # a topic's rate: its arrivals in the last 10 s (min_hz in expected_modules.yaml)
NEVER_S = 15.0               # everything it needs has flowed this long, and a module still published nothing at all
STALL_S = 1.0                # the watcher itself did not run this long (CPU full): topic ages are not trusted across it
WRITE_S = 1.0                # status.json: on every change, else once a second
AUTO_RELOAD_QUIET_S = 3.0    # after a GPU module failed at start: the rest up and this long quiet, then load it again
AUTO_RELOAD_LIMIT_S = 130.0  # no result by then = it failed (launch_restarter.LOAD_TIMEOUT_S is 120)

STATE_DIR = os.path.expanduser(os.environ.get("NERO_MODULE_WATCH_DIR", "~/.local/state/nero-module-watch"))
KERN_LOG = "/var/log/kern.log"
GPU_SCHED = "/sys/kernel/debug/17000000.gpu/fifo/sched"
GPU_DEV_PREFIXES = ("/dev/nvgpu", "/dev/nvhost-gpu", "/dev/nvhost-as-gpu", "/dev/nvhost-ctrl-gpu", "/dev/nvmap")


def find_launch_log(launch_pid: int, log_root: str | None = None) -> str | None:
    """ros2 launch logs to <ROS_LOG_DIR | ROS_HOME/log | ~/.ros/log>/<date>-<host>-<pid>/launch.log."""
    roots = [log_root] if log_root else []
    if os.environ.get("ROS_LOG_DIR"):
        roots.append(os.environ["ROS_LOG_DIR"])
    if os.environ.get("ROS_HOME"):
        roots.append(os.path.join(os.environ["ROS_HOME"], "log"))
    roots.append(os.path.expanduser("~/.ros/log"))
    for root in roots:
        hits = sorted(glob.glob(os.path.join(root, f"*-{launch_pid}", "launch.log")), key=os.path.getmtime)
        if hits:
            return hits[-1]
    return None


def proc_identity(pid: int) -> dict | None:
    """exe / __node / __ns from /proc/<pid>/cmdline (what a launch label really is)."""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
    except OSError:
        return None
    from launchlog import cmd_identity
    return cmd_identity(" ".join(argv))


class Tail:
    """New complete lines of a growing file."""

    def __init__(self, path: str):
        self.path = path
        self.pos = 0
        self.buf = b""
        self.n = 0

    def lines(self) -> list:
        try:
            with open(self.path, "rb") as f:
                f.seek(self.pos)
                data = f.read()
                self.pos = f.tell()
        except OSError:
            return []
        if not data:
            return []
        data = self.buf + data.replace(b"\0", b"")
        parts = data.split(b"\n")
        self.buf = parts.pop()
        out = []
        for p in parts:
            self.n += 1
            out.append((self.n, p.decode("utf-8", errors="replace")))
        return out


class WatchCore:
    def __init__(self, expected: Expected, launch_log: str, t_launch: float | None = None, own_pid: int | None = None,
                 state_dir: str = STATE_DIR, clock=time.time, capture: bool = True, auto_reload: bool = False):
        self.x = expected
        self.clock = clock
        self.tail = Tail(launch_log)
        self.launch_log = launch_log
        self.own_pid = own_pid if own_pid is not None else os.getpid()
        first = None
        try:
            with open(launch_log, "r", errors="replace") as f:
                from launchlog import line_time
                first = line_time(f.readline())
        except OSError:
            pass
        self.mc = ModuleCheck(expected, t_launch or first or clock())
        self.state_dir = state_dir
        self.capture_on = capture
        self.recent = []                 # last ~400 launch lines, for captures
        self.topic_seen = {}             # topic -> last arrival (wall time)
        self.topic_times = {}            # topic -> arrivals in the last RATE_WINDOW_S
        self.auto_reload = auto_reload
        self.reload = {}                 # failure module -> {"state": "running|failed|ok", "t": when asked}
        self.topic_armed = set()         # topics seen at least once (a silence counts only after that)
        self.needs_since = {}            # topic never seen -> since when everything it needs flows
        self.topic_first = {}            # topic -> first check with messages (its rate counts from 15 s later)
        self.topic_pubs = {}             # topic -> publisher count (graph)
        self.vehicle = {}                # {"op_mode": str, "speed": float, "still_since": t}
        self.captured = set()            # failure keys already captured
        self.events_path = os.path.join(state_dir, "events.jsonl")
        self.status_path = os.path.join(state_dir, "status.json")
        self._last_key, self._last_write, self._last_step = None, 0.0, None
        # One launch = one process group (the panel starts each in its own). The panel reads its own launch's file: a sim
        # or a hand-started launch on this machine writes its own.
        try:
            self.launch_pgid = os.getpgid(os.getppid())
        except OSError:
            self.launch_pgid = 0
        self.launch_status_path = os.path.join(state_dir, f"status-{self.launch_pgid}.json")
        if clock() - self.mc.t_launch > expected.start_timeout_s:
            # started again long after Launch (respawn="true"): the start is over, nothing is loaded or restarted by itself
            self.auto_reload, self.mc.late = False, True
        os.makedirs(state_dir, exist_ok=True)
        self._drop_old_status()

    # -- inputs -----------------------------------------------------------
    def poll_log(self) -> int:
        n = 0
        now = self.clock()
        for line_no, line in self.tail.lines():
            self.recent.append(line)
            if len(self.recent) > 400:
                del self.recent[:100]
            ev = parse_line(line, line_no, now=now)
            if ev is None:
                continue
            n += 1
            self.mc.feed(ev)
            if ev.kind == "started":
                ident = proc_identity(int(ev["pid"]))
                if ident:
                    self.mc.name_process(ev["proc"], ident)
        return n

    def begin_stop(self, why: str = "SIGINT") -> None:
        self.mc.begin_stop(self.clock(), why)

    def graph(self, node_names, topic_pubs: dict) -> None:
        self.mc.set_graph(node_names, self.clock())
        self.topic_pubs = dict(topic_pubs)

    def topic_arrived(self, topic: str) -> None:
        t = self.clock()
        self.topic_seen[topic] = t
        self.topic_armed.add(topic)
        q = self.topic_times.setdefault(topic, collections.deque())
        q.append(t)
        while q and t - q[0] > RATE_WINDOW_S:
            q.popleft()

    def set_vehicle(self, op_mode: str | None = None, speed: float | None = None) -> None:
        now = self.clock()
        if op_mode is not None:
            if op_mode != self.vehicle.get("op_mode"):
                self.vehicle["mode_since"] = now
            self.vehicle["op_mode"] = op_mode
        if speed is not None:
            self.vehicle["speed"] = speed
            if abs(speed) < 0.01:
                self.vehicle.setdefault("still_since", now)
            else:
                self.vehicle.pop("still_since", None)
        self.vehicle["at"] = now

    # -- one automatic reload of a GPU module that failed at start -----------
    def _reloadable(self) -> list:
        """The active failures, if a reload of each alone can bring this start up; else []."""
        act = self.mc.active_failures()
        ok = act and self.mc.t_ready is None and all(
            f["gpu"] and f["kind"] in ("load_failed", "exited", "crash")
            and not str(f.get("label", "")).startswith("component_container") for f in act)
        return act if ok else []

    def reload_pending(self) -> bool:
        """The panel's restart of all of Autoware waits while this may still fix the start."""
        act = self._reloadable() if self.auto_reload and self.mc.stop_t is None else []
        return any(self.reload.get(f["module"], {}).get("state") in (None, "running") for f in act)

    def next_reload(self) -> dict | None:
        """The command for launch_restarter.py, once per module and launch: when every other module is up (the
        containers are not busy loading) and nothing failed for 3 s. Loading a module moves nothing."""
        act = self._reloadable() if self.auto_reload and self.mc.stop_t is None else []
        now = self.clock()
        for f in act:
            r = self.reload.get(f["module"])
            if r and r["state"] == "running":
                if now - r["t"] > AUTO_RELOAD_LIMIT_S:
                    r["state"] = "failed"
                return None                          # one at a time
        v = self.vehicle
        if not act or v.get("op_mode") == "AUTONOMOUS" or abs(v.get("speed") or 0.0) > 0.01:
            return None
        failed = {f["module"] for f in act}
        if set(self.mc.missing_nodes()) - failed or any(self.mc.started[e] < n for e, n in self.x.procs.items()):
            return None
        if now - max(f["t"] for f in act) < AUTO_RELOAD_QUIET_S:
            return None
        for f in act:
            if f["module"] not in self.reload:
                self.reload[f["module"]] = {"state": "running", "t": now}
                return {"id": f"auto-{int(now)}", "module": f.get("label") or f["module"]}
        return None

    def reload_result(self, doc: dict) -> None:
        """launch_restarter's answer to an automatic reload (the module itself shows up in launch.log)."""
        if not str(doc.get("id", "")).startswith("auto-") or doc.get("state") not in ("ok", "failed"):
            return
        for r in self.reload.values():
            if r["state"] == "running":
                r["state"] = doc["state"]
                r["msg"] = doc.get("msg", "")

    # -- evaluation -------------------------------------------------------
    def step(self) -> dict:
        self.poll_log()
        now = self.clock()
        bad = {}
        if self._last_step is not None and now - self._last_step > STALL_S:
            gap = now - self._last_step          # messages of the stall may still wait in the queue: not "silent" yet
            self.topic_seen = {k: min(now, t + gap) for k, t in self.topic_seen.items()}
        self._last_step = now
        mode = self.vehicle.get("op_mode")
        for tp in self.x.topics:
            name = tp["name"]
            if tp.get("ready") and self.mc.t_ready is None:
                # at start: the module's output must at least have a publisher (a loaded node always has one)
                if self.mc.graph_nodes is None:
                    bad[name] = "ROS graph not read yet"
                elif self.topic_pubs.get(name, 0) == 0:
                    bad[name] = "no publisher"
                continue
            if tp.get("modes") and (mode not in tp["modes"] or now - self.vehicle.get("mode_since", now) <= float(
                    tp.get("timeout_s", 3.0))):
                continue                         # only expected in these operation modes
            why = self._topic_problem(tp, now)
            if why:
                bad[name] = why
        self.mc.set_topics(bad, now)
        self.mc.tick(now)
        doc = self.status()
        if self.capture_on:
            for f in doc["failures"]:
                key = (f["kind"], f["module"], round(f["t"] or 0, 1))
                if key not in self.captured:
                    self.captured.add(key)
                    self._log_event(f)
                    threading.Thread(target=self.capture, args=(f,), daemon=True).start()
        key = (doc["phase"], doc["up"], doc["why"], doc["failures_all"], doc["n_warnings"], doc["reloading"])
        if key != self._last_key or not 0 <= now - self._last_write < WRITE_S:
            self._last_key, self._last_write = key, now
            self._write_status(doc)
        return doc

    def _flowing(self, name: str, now: float) -> bool:
        return name in self.topic_armed and now - self.topic_seen.get(name, 0.0) <= 1.0

    def _topic_problem(self, tp: dict, now: float) -> str | None:
        """"silent ...", "slow ...", "no picture ..." or None for one expected output."""
        name = tp["name"]
        if name not in self.topic_armed:
            needs = tp.get("needs") or []        # loaded, but not one message although all it needs flows
            if self.mc.t_ready is None or not needs or not all(self._flowing(n, now) for n in needs):
                self.needs_since.pop(name, None)
                return None
            t0 = self.needs_since.setdefault(name, now)
            return f"silent since it loaded ({now - t0:.0f} s)" if now - t0 > NEVER_S else None
        age = now - self.topic_seen.get(name, now)
        if age > float(tp.get("timeout_s", 3.0)):
            if tp.get("input") and self.topic_pubs.get(tp["input"], 0) == 0:
                return "no picture: the camera driver does not run"
            return f"silent {age:.1f} s"
        if tp.get("min_hz") and self.mc.t_ready is not None:
            q = self.topic_times.get(name) or ()
            first = self.topic_first.setdefault(name, now)
            hz = sum(1 for t in q if now - t <= RATE_WINDOW_S) / RATE_WINDOW_S
            if now - max(first, self.mc.t_ready) > RATE_WINDOW_S + 5.0 and hz < float(tp["min_hz"]):
                return f"slow {hz:.1f} Hz"
        return None

    def status(self) -> dict:
        s = self.mc.status()
        now = self.clock()
        v = dict(self.vehicle)
        v["still_s"] = round(now - v["still_since"], 1) if "still_since" in v else 0.0
        v.pop("still_since", None)
        pending = self.reload_pending()
        s["reloading"] = pending
        s["reloads"] = {short(k): v["state"] for k, v in self.reload.items()}
        s["restartable"] = s["restartable"] and not pending
        s.update({"pid": os.getpid(), "updated": now, "launch_log": self.launch_log, "vehicle": v,
                  "source": self.x.source, "launch_pgid": self.launch_pgid})
        return s

    # -- records ----------------------------------------------------------
    def _write_status(self, doc: dict) -> None:
        text = json.dumps(doc)
        for path in (self.launch_status_path, self.status_path):
            tmp = path + f".{os.getpid()}.tmp"
            try:
                with open(tmp, "w") as f:
                    f.write(text)
                os.replace(tmp, path)
            except OSError:
                pass

    def _drop_old_status(self) -> None:
        """Files of launches that are gone."""
        for path in glob.glob(os.path.join(self.state_dir, "status-*.json")):
            try:
                os.killpg(int(path.rsplit("-", 1)[1][:-5]), 0)
            except ProcessLookupError:
                try:
                    os.unlink(path)
                except OSError:
                    pass
            except (ValueError, OSError):
                pass

    def _log_event(self, f: dict) -> None:
        rec = dict(f)
        rec["at"] = self.clock()
        rec["launch_log"] = self.launch_log
        try:
            with open(self.events_path, "a") as fh:
                fh.write(json.dumps(rec) + "\n")
        except OSError:
            pass

    def capture(self, f: dict) -> str | None:
        """Everything needed to study the failure later; the kernel journal does not survive a reboot."""
        stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(f["t"] or self.clock()))
        d = os.path.join(self.state_dir, "captures", f"{stamp}-{f['kind']}-{short(f['module'])[:40]}")
        try:
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, "failure.json"), "w") as fh:
                json.dump(f, fh, indent=1)
            with open(os.path.join(d, "launch_lines.txt"), "w") as fh:
                fh.write("\n".join(self.recent[-200:]) + "\n")
            if f.get("gpu") or f["kind"] in ("load_failed", "exited", "crash", "timeout"):
                gpu = gpu_holders()
                with open(os.path.join(d, "gpu_processes.txt"), "w") as fh:
                    fh.write(gpu)
                sched = read_gpu_sched()
                with open(os.path.join(d, "gpu_sched.txt"), "w") as fh:
                    fh.write(sched)
                time.sleep(3.0)           # rsyslog writes the kernel lines a moment later
                with open(os.path.join(d, "kernel_log.txt"), "w") as fh:
                    fh.write(kernel_tail())
            return d
        except OSError:
            return None


def kernel_tail(n: int = 300) -> str:
    try:
        with open(KERN_LOG, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 256 * 1024))
            lines = f.read().decode(errors="replace").splitlines()[-n:]
        return "\n".join(lines) + "\n"
    except OSError as exc:
        return f"(cannot read {KERN_LOG}: {exc})\n"


def read_gpu_sched() -> str:
    """nvgpu's channel table: tsgid -> pid (the kernel's 'preempt timed out for tsgid N' names a TSG).
    Root only: works when the sudo rule nero-module-watch (DEPLOY_CHECKLIST) is installed; never asks for a password."""
    try:
        r = subprocess.run(["sudo", "-n", "/usr/bin/cat", GPU_SCHED], capture_output=True, text=True, timeout=5)
        out = r.stdout if r.returncode == 0 else f"(sudo -n cat {GPU_SCHED} refused: {r.stderr.strip()})\n"
    except (OSError, subprocess.TimeoutExpired) as exc:
        out = f"(cannot read {GPU_SCHED}: {exc})\n"
    return out


def gpu_holders() -> str:
    """Processes with a GPU device open (only our own user's are readable without root)."""
    rows = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            fds = os.listdir(f"/proc/{pid}/fd")
        except OSError:
            continue
        devs = set()
        for fd in fds:
            try:
                tgt = os.readlink(f"/proc/{pid}/fd/{fd}")
            except OSError:
                continue
            if tgt.startswith(GPU_DEV_PREFIXES):
                devs.add(tgt)
        if devs:
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as fh:
                    cmd = fh.read().replace(b"\0", b" ").decode(errors="replace")[:200]
                st = os.stat(f"/proc/{pid}")
            except OSError:
                continue
            rows.append(f"{pid}\t{time.strftime('%H:%M:%S', time.localtime(st.st_ctime))}\t{len(devs)}\t{cmd}")
    return "pid\tstarted\tgpu_fds\tcmd\n" + "\n".join(sorted(rows, key=lambda r: int(r.split()[0]))) + "\n"


def replay_file(expected: Expected, launch_log: str) -> dict:
    """The core over a finished launch.log, as fast as it reads (tests)."""
    ev, (t0, t1, n), _ = read_events(launch_log)
    mc = ModuleCheck(expected, t0)
    for e in ev:
        mc.feed(e)
        mc.tick(e.t)
    return mc.status()
