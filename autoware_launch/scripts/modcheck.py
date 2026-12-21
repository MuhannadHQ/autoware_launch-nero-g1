"""The module check: did every expected Autoware module start, and is it still up?

Pure Python (stdlib + optional PyYAML), no ROS. One rule set, three users:
  - the live watcher (nero_module_watch.py): launch.log events + the ROS graph + Autoware's topic checks;
  - the replay over the car's old launch.logs (replay.py), with no graph;
  - unit tests.

Phases: LAUNCHING (modules loading: "37 of 84") -> READY (all up) | FAILED (something missing or dead);
STOPPING once a Stop has begun (nothing after it counts). FAILED can return to READY when the cause clears
(a respawned process back, a silent topic flowing again, a module restarted by launch_restarter.py). Launch by itself
never retries a failed load or a dead process.
"""
from __future__ import annotations

import collections
import re

from launchlog import Event, cmd_identity, proc_exe

CUDA_RX = re.compile(r"cuda|CUDA|nvinfer|TensorRT|cudaError")

# xsens_mti_node (exit 255) respawns about every 2 s while the IMU is gone (11-26 USB loss). One respawn is a
# warning; this many within RESPAWN_WINDOW_S, or not back within RESPAWN_BACK_S, is a failure.
RESPAWN_LOOP_N = 5          # evidence 11-01..12-21: benign starts have <= 3 xsens deaths a minute, the 11-26 USB loss 26-37
RESPAWN_WINDOW_S = 60.0
RESPAWN_BACK_S = 10.0       # every benign xsens respawn was back within 0.9 s
RESPAWN_SETTLE_S = 5.0      # a respawned process blocks engage until it has run this long again
# failures that end a start for good (launch never retries them); "restarting" clears by itself
STOP_SIGNALS_N = 3          # a Stop signals every process at once; one node killed by hand is not a Stop
STOP_SIGNALS_S = 3.0
SIGNALLED_S = 10.0          # a process that got a signal and dies within this time did not crash
WATCHER_EXE = "nero_module_watch.py"
FATAL_KINDS = ("load_failed", "crash", "exited", "timeout", "respawn_loop", "respawn_slow")
# A node that has no "Loaded" line but is seen alive (graph, or its own log lines in a replay) loaded with its
# answer lost (rcl "failed to send response ... load_node (timeout)"): a warning, not a failure.
GRAPH_GONE_S = 5.0          # an expected node absent from the ROS graph this long after READY = gone


class Expected:
    """config/nero/expected_modules.yaml, or built in code (replay, tests)."""

    def __init__(self, nodes: dict, procs: dict, respawn=(), oneshot=(), topics=(), start_timeout_s=240.0,
                 groups: dict | None = None, gpu=(), source=""):
        self.nodes = dict(nodes)                  # full node name -> container
        self.procs = collections.Counter(procs)  # exe -> how many processes of it
        self.respawn = set(respawn)              # exes launch respawns (respawn="true")
        self.oneshot = set(oneshot)              # exes that end by design (exit 0)
        self.topics = list(topics)               # [{name, module, group, ready: bool}]
        self.start_timeout_s = float(start_timeout_s)
        self.groups = dict(groups or {})         # node name or exe -> group (perception, planning, ...)
        self.gpu = set(gpu)                      # node names that create a CUDA context
        self.source = source

    @classmethod
    def from_doc(cls, doc: dict) -> "Expected":
        nodes, groups, gpu = {}, {}, set()
        for n in doc.get("nodes") or []:
            nodes[n["name"]] = n.get("container", "")
            if n.get("group"):
                groups[n["name"]] = n["group"]
            if n.get("gpu"):
                gpu.add(n["name"])
        procs, respawn, oneshot = {}, set(), set()
        for p in doc.get("processes") or []:
            procs[p["exe"]] = int(p.get("count", 1))
            if p.get("respawn"):
                respawn.add(p["exe"])
            if p.get("oneshot"):
                oneshot.add(p["exe"])
            if p.get("group"):
                groups[p["exe"]] = p["group"]
            if p.get("gpu"):
                gpu.add(p["exe"])
        return cls(nodes, procs, respawn, oneshot, doc.get("topics") or [],
                   doc.get("start_timeout_s", 240.0), groups, gpu, doc.get("source", ""))

    @classmethod
    def load(cls, path) -> "Expected":
        import yaml
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_doc(yaml.safe_load(f))

    def group_of(self, key: str) -> str:
        if key in self.groups:
            return self.groups[key]
        for prefix, g in (("/perception", "perception"), ("/planning", "planning"), ("/control", "control"),
                          ("/localization", "localization"), ("/sensing", "sensing"), ("/vehicle", "vehicle"),
                          ("/system", "system"), ("/map", "map"), ("/adapi", "api"), ("/autoware_api", "api")):
            if key.startswith(prefix):
                return g
        return "other"


def short(name: str) -> str:
    return name.rsplit("/", 1)[-1] if name else name


class ModuleCheck:
    def __init__(self, expected: Expected, t_launch: float):
        self.x = expected
        self.t_launch = t_launch
        self.t = t_launch
        self.phase = "LAUNCHING"
        self.loaded = {}                 # node -> t
        self.extra_nodes = {}            # loaded but not expected -> t
        self.started = collections.Counter()
        self.label_pid = {}              # "exe-N" -> pid (latest)
        self.label_ident = {}            # "exe-N" -> {"exe","node","ns"} (from a died cmd or /proc)
        self.down = {}                   # label -> t it died (respawners waiting to come back)
        self.respawns = collections.defaultdict(list)   # label -> [t, ...]
        self.back = {}                   # label -> t it started again after a respawn
        self.to_replace = []             # labels launch_restarter.py is starting again under a new label
        self.replaced = {}               # new label -> (old label, t): the old one's failure clears once it settled
        self.failures = []               # dicts; a failure with "cleared" set no longer counts
        self.warnings = []
        self.stop_t = None
        self.signalled = {}              # label -> t it got (or was sent) SIGINT / SIGTERM
        self.late = False                # the watcher came back mid-run: nothing it finds belongs to the start
        self.held = []                   # deaths of signalled processes: failures only if no Stop follows
        self.t_ready = None
        self.graph_nodes = None          # set of full node names, or None when there is no graph
        self.graph_since = {}            # node -> t first seen missing from the graph after READY
        self.topic_bad = {}              # topic -> why (from Autoware's topic checks)
        self.alive_hint = set()          # nodes seen alive another way (replay: their own log lines)

    # -- inputs -------------------------------------------------------------
    def feed(self, ev: Event) -> None:
        self.t = max(self.t, ev.t)
        k = ev.kind
        if k in ("user_stop", "stop"):
            self.begin_stop(ev.t, k)
            return
        if self.stop_t is not None:
            return                       # nothing after a Stop counts
        if k in ("signal_sent", "signal_got"):
            self.signalled[ev["proc"]] = ev.t
            recent = [t for t in self.signalled.values() if abs(ev.t - t) <= STOP_SIGNALS_S]
            if len(recent) >= STOP_SIGNALS_N:
                self.begin_stop(min(recent), k)
            return
        if k in ("started", "died", "finished", "respawning") and proc_exe(ev["proc"]) == WATCHER_EXE:
            return                       # the watcher itself (respawn="true"): not a module of its own list
        if k in ("died", "finished") and not getattr(ev, "released", False) \
                and ev.t - self.signalled.get(ev["proc"], -1e9) <= SIGNALLED_S:
            self.held.append(ev)         # is this the first death of a Stop? tick() decides
            return
        if k == "loaded":
            node = ev["node"]
            if node in self.x.nodes:
                self.loaded[node] = ev.t
                self._clear(node, "load_failed")      # restarted alone (launch_restarter.py)
                self._clear(node, "node_gone")
            else:
                self.extra_nodes[node] = ev.t
        elif k == "load_failed":
            node = ev["node"]
            full = self._full_name(node, ev["container"])
            why = ev["why"] or ""
            gpu = bool(CUDA_RX.search(why)) or full in self.x.gpu
            self._clear(full, "load_failed")          # failed again: one module, one failure
            self._fail("load_failed", full, why, ev, gpu=gpu)
        elif k == "respawning":
            self.to_replace.append(ev["proc"])
        elif k == "started":
            label, pid = ev["proc"], int(ev["pid"])
            exe = proc_exe(label)
            old = next((o for o in self.to_replace if proc_exe(o) == exe), None) if label not in self.label_pid else None
            if old is not None:
                self.to_replace.remove(old)
                self.replaced[label] = (old, ev.t)
                if old in self.label_ident:
                    self.label_ident[label] = self.label_ident[old]
            elif label in self.down:
                back_s = ev.t - self.down.pop(label)
                self._clear(self._name(label), "respawn_slow")
                self.back[label] = ev.t
                self.warnings.append({"t": ev.t, "kind": "respawned", "module": self._name(label),
                                      "why": f"back after {back_s:.1f} s", "line": ev.line})
            elif label not in self.label_pid:
                self.started[exe] += 1
            self.label_pid[label] = pid
        elif k == "died" or k == "finished":
            label = ev["proc"]
            exe = proc_exe(label)
            if k == "died":
                self.label_ident[label] = cmd_identity(ev["cmd"])
            if k == "finished" and exe in self.x.oneshot:
                return
            rc = ev["rc"] if k == "died" else "0"
            if label in self.replaced:               # the restarted one ended too: its new failure replaces the old
                old, _t = self.replaced.pop(label)
                for kind in ("crash", "exited"):
                    self._clear(self._name(old), kind)
            if exe in self.x.respawn:
                self.down[label] = ev.t
                ts = [t for t in self.respawns[label] if ev.t - t <= RESPAWN_WINDOW_S] + [ev.t]
                self.respawns[label] = ts
                self.back.pop(label, None)
                name = self._name(label)
                if len(ts) >= RESPAWN_LOOP_N:
                    if not self._active(name, "respawn_loop"):
                        self._fail("respawn_loop", name, f"exit {rc}, {len(ts)} times in {RESPAWN_WINDOW_S:.0f} s", ev)
                elif not self._active(name, "restarting"):
                    self._fail("restarting", name, f"exit {rc}; launch restarts it", ev, label=label)
                self.warnings.append({"t": ev.t, "kind": "respawn", "module": name,
                                      "why": f"exit {rc}; launch restarts it", "line": ev.line})
                return
            why = f"exit {rc}" + (" (SIGSEGV)" if rc == "-11" else " (SIGABRT)" if rc == "-6" else
                                  " (ended by itself)" if rc == "0" else "")
            self._fail("exited" if rc == "0" else "crash", self._name(label), why, ev, label=label,
                       gpu=exe in self.x.gpu)

    def begin_stop(self, t: float, why: str = "stop") -> None:
        if self.stop_t is None:
            self.stop_t = t
            self.phase = "STOPPING"

    def set_graph(self, names, t: float) -> None:
        """Live: the full names of the nodes in the ROS graph now."""
        self.graph_nodes = set(names)
        self.t = max(self.t, t)

    def set_topics(self, bad: dict, t: float) -> None:
        """Live: {topic: why} for the expected topics Autoware's topic checks call not OK now."""
        self.topic_bad = dict(bad)
        self.t = max(self.t, t)

    # -- evaluation ---------------------------------------------------------
    def tick(self, t: float) -> str:
        self.t = max(self.t, t)
        if self.stop_t is not None:
            return self.phase
        now = self.t
        for ev in [e for e in self.held if now - e.t > STOP_SIGNALS_S]:
            self.held.remove(ev)
            ev.released = True
            self.feed(ev)
        # respawned processes: engage stays blocked until each has run RESPAWN_SETTLE_S again
        for label, t_back in list(self.back.items()):
            if now - t_back >= RESPAWN_SETTLE_S:
                self._clear(self._name(label), "restarting")
                del self.back[label]
        for label, (old, t_new) in list(self.replaced.items()):
            if now - t_new >= RESPAWN_SETTLE_S:
                for kind in ("crash", "exited"):
                    self._clear(self._name(old), kind)
                del self.replaced[label]
        for label, ts in self.respawns.items():
            if ts and now - ts[-1] > RESPAWN_WINDOW_S and label not in self.down:
                self._clear(self._name(label), "respawn_loop")
        # respawners not back in time
        for label, t_down in list(self.down.items()):
            if now - t_down > RESPAWN_BACK_S and not self._active(label, "respawn_slow"):
                self._fail("respawn_slow", self._name(label), f"not back {now - t_down:.0f} s after it died",
                           None, t=now)
        missing = self.missing_nodes()
        ready_nodes = not missing and all(self.started[e] >= n for e, n in self.x.procs.items())
        ready_topics = not any(tp.get("ready", True) and tp["name"] in self.topic_bad for tp in self.x.topics)
        if self.t_ready is None:
            if ready_nodes and ready_topics:
                self.t_ready = now
                for f in self.failures:
                    if f["kind"] == "timeout" and f["cleared"] is None:
                        f["cleared"] = now
                for node in self.x.nodes:
                    if node not in self.loaded:
                        self.warnings.append({"t": now, "kind": "answer_lost", "module": node,
                                              "why": "no 'Loaded' line, but the node is alive"})
            elif now - self.t_launch >= self.x.start_timeout_s and not self._active_kind("timeout"):
                miss_p = [f"{e} ({self.started[e]} of {n})" for e, n in self.x.procs.items() if self.started[e] < n]
                what = ", ".join([short(m) for m in missing] + miss_p)
                bad_t = [tp["name"] for tp in self.x.topics if tp.get("ready", True) and tp["name"] in self.topic_bad]
                if bad_t:
                    what = ", ".join(x for x in (what, "silent: " + ", ".join(bad_t)) if x)
                stale = "" if any(f["kind"] == "load_failed" for f in self.failures) else \
                    f"; if a package changed the modules since, the expected list ({self.x.source}) needs an update"
                self._fail("timeout", what, f"not up {self.x.start_timeout_s:.0f} s after Launch{stale}", None, t=now,
                           missing=missing)
        else:
            # after READY: an expected node gone from the graph, a silent topic
            if self.graph_nodes is not None:
                for node in self.x.nodes:
                    if node in self.graph_nodes:
                        self.graph_since.pop(node, None)
                        self._clear(node, "node_gone")
                    else:
                        t0 = self.graph_since.setdefault(node, now)
                        if now - t0 >= GRAPH_GONE_S and not self._active(node, "node_gone"):
                            self._fail("node_gone", node, "no longer in the ROS graph", None, t=now)
            for tp in self.x.topics:
                name, mod = tp["name"], tp.get("module") or tp["name"]
                why = self.topic_bad.get(name)
                kind = None if why is None else ("topic_slow" if why.startswith("slow") else
                                                 "no_input" if why.startswith("no picture") else "topic_silent")
                for k2 in ("topic_silent", "topic_slow", "no_input"):
                    if k2 != kind:
                        self._clear(mod, k2)
                if kind and not self._active(mod, kind):
                    self._fail(kind, mod, f"{name}: {why}", None, t=now, topic=name)
        act = self.active_failures()
        if self.t_ready is None and all(f["kind"] == "restarting" for f in act):
            self.phase = "LAUNCHING"     # xsens_mti_node often restarts once while starting: the start is not over
        else:
            self.phase = "FAILED" if act else "READY"
        return self.phase

    def missing_nodes(self) -> list:
        out = []
        for node in self.x.nodes:
            if node in self.loaded:
                continue
            if self.graph_nodes is not None and node in self.graph_nodes:
                continue
            if node in self.alive_hint:
                continue
            out.append(node)
        return out

    def down_now(self) -> tuple:
        """(nodes, processes) that were up and are not: gone nodes, dead processes, every node of a dead container."""
        nodes, procs = set(), 0
        for f in self.active_failures():
            if f["kind"] == "node_gone":
                nodes.add(f["module"])
            elif f["kind"] in ("crash", "exited", "restarting", "respawn_loop", "respawn_slow"):
                procs += 1
                nodes.update(n for n, c in self.x.nodes.items() if c == f["module"])
        return nodes, procs

    # -- failures -----------------------------------------------------------
    def _fail(self, kind, module, why, ev, t=None, gpu=False, **extra):
        f = {"t": ev.t if ev is not None else t, "kind": kind, "module": module, "group": self.x.group_of(module),
             "why": why, "gpu": gpu, "line": ev.line if ev is not None else "", "cleared": None,
             "during": "start" if self.t_ready is None and not self.late else "run"}
        f.update(extra)
        self.failures.append(f)
        self.phase = "FAILED"

    def _clear(self, module, kind):
        for f in self.failures:
            if f["module"] == module and f["kind"] == kind and f["cleared"] is None:
                f["cleared"] = self.t

    def _active(self, module, kind) -> bool:
        return any(f["module"] == module and f["kind"] == kind and f["cleared"] is None for f in self.failures)

    def _active_kind(self, kind) -> bool:
        return any(f["kind"] == kind and f["cleared"] is None for f in self.failures)

    def active_failures(self) -> list:
        return [f for f in self.failures if f["cleared"] is None]

    def _full_name(self, node: str, container: str) -> str:
        if node.startswith("/"):
            return node
        for full in self.x.nodes:
            if full.rsplit("/", 1)[-1] == node and self.x.nodes[full].strip("/").endswith(container.strip("/")):
                return full
        for full in self.x.nodes:
            if full.rsplit("/", 1)[-1] == node:
                return full
        return node

    def _name(self, label: str) -> str:
        ident = self.label_ident.get(label)
        if ident and ident.get("node"):
            ns = ident.get("ns") or ""
            return (ns.rstrip("/") + "/" + ident["node"]) if ns else ident["node"]
        if ident and ident.get("exe"):
            return ident["exe"]
        return label

    def name_process(self, label: str, ident: dict) -> None:
        """Live: what /proc/<pid>/cmdline says this launch label is."""
        self.label_ident[label] = ident

    # -- output -------------------------------------------------------------
    def status(self) -> dict:
        act = self.active_failures()
        n_exp = len(self.x.nodes) + sum(self.x.procs.values())
        gone, dead = self.down_now()
        n_up = (len(self.x.nodes) - len(gone | set(self.missing_nodes()))
                + max(0, sum(min(self.started[e], n) for e, n in self.x.procs.items()) - dead))
        engage_ok = self.phase == "READY"
        if self.phase == "READY":
            why = ""
        elif self.phase == "LAUNCHING":
            why = f"Autoware is starting: {n_up} of {n_exp} modules up"
        elif self.phase == "STOPPING":
            why = "Autoware is stopping"
        else:
            why = "; ".join(f"{short(f['module'])}: {f['kind'].replace('_', ' ')} ({f['why']})" for f in act[:3])
            if len(act) > 3:
                why += f"; +{len(act) - 3} more"
        return {
            "phase": self.phase, "t": self.t, "t_launch": self.t_launch,
            "elapsed_s": round(self.t - self.t_launch, 1),
            "t_ready": self.t_ready, "stop_t": self.stop_t,
            "up": n_up, "expected": n_exp,
            "missing": [short(m) for m in self.missing_nodes()] if self.phase != "READY" else [],
            "failures": act, "failures_all": len(self.failures),
            "warnings": self.warnings[-20:], "n_warnings": len(self.warnings),
            "engage_ok": engage_ok, "why": why,
            # one automatic Autoware restart is worth trying only for failed GPU loads at start
            "restartable": bool(act) and all(f["kind"] in ("load_failed", "exited", "crash") and f["gpu"]
                                             and f["during"] == "start" for f in act),
        }
