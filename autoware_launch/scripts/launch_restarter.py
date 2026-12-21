"""Restart one Autoware module from inside the running `ros2 launch` process (switch NERO_MODULE_WATCH=1).

Ahmed 2026-12-21: a Restart button "that restarts whats needed wether its a module or the gpu or autoware". Only the
launch process knows exactly how each module was started, so it keeps that and can do it again:

- composable nodes: every LoadNode request launch sends is kept as sent (same parameters, remaps, extra arguments);
  a reload sends the same request to the same container again;
- standalone processes: every start's cmd, cwd and env are kept; a respawn runs the same command as a new process of
  this launch, so a normal Stop ends it like the others.

Commands (std_msgs/String, JSON) on /nero/module_watch/restart_cmd: {"id": "...", "module": "<node or process label>"}
Answers on /nero/module_watch/restart_result: {"id", "module", "op": "load|respawn", "state": "running|ok|failed", "msg"}

It refuses a composable node that is still loaded, a process that is still alive, and any container: a dead container
took all its modules with it, which is a restart of Autoware (the bridge does that through nero-car).
Nothing here runs by itself: with no command, launch behaves exactly as without this file.
"""
from __future__ import annotations

import json
import os
import re
import threading

CMD_TOPIC = "/nero/module_watch/restart_cmd"
RESULT_TOPIC = "/nero/module_watch/restart_result"
LOAD_TIMEOUT_S = 120.0       # a cold CenterPoint load takes ~20 s (TensorRT engine from disk)
SERVICE_TIMEOUT_S = 5.0
RESPAWN_CHECK_S = 5.0        # a respawned process that ends within this time failed again


def full_name(namespace: str, name: str) -> str:
    ns = "/" + (namespace or "").strip("/")
    return (ns if ns != "/" else "") + "/" + name


def pid_alive(pid) -> bool:
    try:
        with open(f"/proc/{int(pid)}/stat", "r") as f:
            return f.read().rsplit(")", 1)[-1].split()[0] != "Z"
    except (OSError, ValueError, IndexError, TypeError):
        return False


class Registry:
    """What launch started, by name."""

    def __init__(self):
        self.nodes = {}        # full node name -> {"container", "request"}
        self.procs = {}        # process label ("exe-60") -> {"cmd", "cwd", "env", "pid", "exe"}
        self.lock = threading.Lock()

    def add_node(self, container: str, request) -> None:
        name = request.node_name
        if not name:                 # its real name is not known here: never offered for a restart
            return
        with self.lock:
            self.nodes[full_name(request.node_namespace, name)] = {"container": container, "request": request}

    def add_proc(self, label: str, cmd, cwd, env, pid, respawn: bool = False) -> None:
        with self.lock:
            self.procs[label] = {"cmd": list(cmd), "cwd": cwd, "env": dict(env) if env is not None else None,
                                 "pid": pid, "exe": re.sub(r"-\d+$", "", label), "respawn": respawn}

    def find(self, module: str) -> tuple:
        """("load", node name, entry) | ("respawn", label, entry) | ("", why, None)."""
        module = (module or "").strip()
        with self.lock:
            if module in self.nodes:
                return "load", module, self.nodes[module]
            if module in self.procs:
                return "respawn", module, self.procs[module]
            hits = [n for n in self.nodes if n.rsplit("/", 1)[-1] == module.rsplit("/", 1)[-1]]
            if len(hits) == 1:
                return "load", hits[0], self.nodes[hits[0]]
            if len(hits) > 1:
                return "", f"{len(hits)} modules are called '{module}': give the full name", None
        return "", f"this launch never started a module '{module}'", None


def refusal(kind: str, name: str, entry: dict, loaded) -> str:
    """Why this module cannot be restarted alone, or "". `loaded`: names now in its container (None = not known)."""
    if kind == "respawn":
        if entry["exe"].startswith("component_container"):
            return f"{name} is a container: all its modules went with it, restart Autoware"
        if entry.get("respawn"):
            return f"{name} is restarted by launch itself"
        if pid_alive(entry["pid"]):
            return f"{name} is still running"
        return ""
    if loaded is None:
        return f"its container {entry['container']} does not answer: restart Autoware"
    if name in loaded:
        return f"{name} is still loaded in {entry['container']}"
    return ""


class Restarter:
    """The launch side: hooks, the ROS topics, the restart itself. One restart at a time."""

    def __init__(self, context, logger, load_logger):
        self.context = context
        self.log = logger
        self.load_log = load_logger      # same name as launch_ros's loader: the watcher reads its lines
        self.reg = Registry()
        self.busy = threading.Lock()
        self.pub = None
        self.node = None

    # -- hooks ----------------------------------------------------------------
    def patch_loader(self, cls) -> None:
        """Keep each LoadNode request as launch sends it. The load itself is untouched."""
        orig = cls._load_node
        reg, log = self.reg, self.log

        def _load_node(action, request, context):
            try:
                reg.add_node(getattr(action, "_LoadComposableNodes__final_target_container_name"), request)
            except Exception as exc:  # noqa: BLE001 - keeping a copy must never break a load
                log.warning(f"load request not kept: {exc}")
            return orig(action, request, context)

        cls._load_node = _load_node

    def on_process_start(self, event, _context):
        try:
            self.reg.add_proc(event.process_name, event.cmd, event.cwd, event.env, event.pid,
                              getattr(event.action, "_ExecuteLocal__respawn", False) is True)
        except Exception as exc:  # noqa: BLE001
            self.log.warning(f"process start not kept: {exc}")

    def attach(self, node) -> None:
        from std_msgs.msg import String
        self.node, self._String = node, String
        self.pub = node.create_publisher(String, RESULT_TOPIC, 10)
        node.create_subscription(String, CMD_TOPIC, self.on_cmd, 10)

    # -- commands ----------------------------------------------------------------
    def answer(self, cmd: dict, state: str, msg: str, op: str = "", code: str = "") -> None:
        """code: "busy" (another restart runs), "up" (it still runs): nothing was done, and nothing bigger is needed."""
        doc = {"id": cmd.get("id", ""), "module": cmd.get("module", ""), "op": op, "state": state, "msg": msg,
               "code": code}
        (self.log.error if state == "failed" else self.log.info)(f"restart {doc['module']}: {state}: {msg}")
        try:
            self.pub.publish(self._String(data=json.dumps(doc)))
        except Exception as exc:  # noqa: BLE001 - at shutdown the publisher may be gone
            self.log.warning(f"answer not sent: {exc}")

    def on_cmd(self, msg) -> None:
        """Runs in launch_ros's executor thread, which also delivers every load answer: never block, never raise here (an
        exception would end that thread, and every later module load with it)."""
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                raise ValueError("not an object")
            threading.Thread(target=self.run, args=(cmd,), daemon=True).start()
        except Exception as exc:  # noqa: BLE001
            self.log.warning(f"restart command not understood ({type(exc).__name__}): {str(msg.data)[:200]!r}")

    def run(self, cmd: dict) -> None:
        if not self.busy.acquire(blocking=False):
            self.answer(cmd, "failed", "another restart is running", code="busy")
            return
        try:
            if self.context.is_shutdown:
                self.answer(cmd, "failed", "Autoware is stopping")
                return
            kind, name, entry = self.reg.find(cmd.get("module", ""))
            if not kind:
                self.answer(cmd, "failed", name)
                return
            loaded = self.loaded_nodes(entry["container"]) if kind == "load" else None
            why = refusal(kind, name, entry, loaded)
            if why:
                self.answer(cmd, "failed", why, kind, "up" if "still " in why or "by launch itself" in why else "")
            elif kind == "load":
                self.load(cmd, name, entry)
            else:
                self.respawn(cmd, name, entry)
        except Exception as exc:  # noqa: BLE001 - never take launch down
            self.answer(cmd, "failed", f"{type(exc).__name__}: {exc}")
        finally:
            self.busy.release()

    def _call(self, srv_type, srv_name, request, timeout_s):
        """A service call from this thread; launch_ros's executor thread completes it. None = no answer in time."""
        client = self.node.create_client(srv_type, srv_name)
        try:
            if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
                return None
            done = threading.Event()
            fut = client.call_async(request)
            fut.add_done_callback(lambda _f: done.set())
            waited = 0.0
            while not done.wait(0.5):
                waited += 0.5
                if waited >= timeout_s or self.context.is_shutdown:
                    fut.cancel()
                    return None
            return fut.result()
        finally:
            self.node.destroy_client(client)

    def loaded_nodes(self, container: str):
        from composition_interfaces.srv import ListNodes
        res = self._call(ListNodes, f"{container}/_container/list_nodes", ListNodes.Request(), SERVICE_TIMEOUT_S)
        return None if res is None else set(res.full_node_names)

    def load(self, cmd: dict, name: str, entry: dict) -> None:
        from composition_interfaces.srv import LoadNode
        container, req = entry["container"], entry["request"]
        self.answer(cmd, "running", f"loading it again in {container}", "load")
        res = self._call(LoadNode, f"{container}/_container/load_node", req, LOAD_TIMEOUT_S)
        if res is None:
            self.answer(cmd, "failed", f"{container} gave no answer in {LOAD_TIMEOUT_S:.0f} s", "load")
        elif res.success:
            self.load_log.info(f"Loaded node '{res.full_node_name}' in container '{container}'")
            self.answer(cmd, "ok", "loaded", "load")
        else:
            self.load_log.error(f"Failed to load node '{name}' of type '{req.plugin_name}' in container "
                                f"'{container}': {res.error_message}")
            self.answer(cmd, "failed", res.error_message or "load failed", "load")

    def respawn(self, cmd: dict, label: str, entry: dict) -> None:
        from launch import LaunchDescription
        from launch.actions import ExecuteProcess
        from launch.events import IncludeLaunchDescription
        started, ended, info = threading.Event(), threading.Event(), {}

        from launch.actions import RegisterEventHandler
        from launch.event_handlers import OnProcessExit, OnProcessStart
        proc = ExecuteProcess(cmd=entry["cmd"], cwd=entry["cwd"], env=entry["env"], name=entry["exe"], output="both")

        def on_start(event, _ctx):
            info["label"], info["pid"] = event.process_name, event.pid
            started.set()

        def on_exit(event, _ctx):
            info["rc"] = event.returncode
            ended.set()
        self.answer(cmd, "running", "starting it again", "respawn")
        self.log.info(f"respawning '{label}'")       # the watcher pairs the next start of this program with it
        ld = LaunchDescription([
            RegisterEventHandler(OnProcessStart(target_action=proc, on_start=on_start)),
            RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit)), proc])
        self.context.asyncio_loop.call_soon_threadsafe(
            self.context.emit_event_sync, IncludeLaunchDescription(ld))
        if not started.wait(10.0):
            self.answer(cmd, "failed", "it did not start", "respawn")
        elif ended.wait(RESPAWN_CHECK_S):
            self.answer(cmd, "failed", f"it ended again (exit {info.get('rc')})", "respawn")
        else:
            with self.reg.lock:
                self.reg.procs.pop(label, None)       # the new label stands for it from now on
            self.answer(cmd, "ok", f"running again (pid {info.get('pid')})", "respawn")


def setup(context, *_args, **_kwargs):
    """OpaqueFunction of nero_module_restarter.launch.py: runs before any module is loaded."""
    import launch.logging
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessStart
    from launch_ros.actions.load_composable_nodes import LoadComposableNodes
    from launch_ros.ros_adapters import get_ros_node
    log = launch.logging.get_logger("nero_module_restarter")
    try:
        r = Restarter(context, log, launch.logging.get_logger("launch_ros.actions.load_composable_nodes"))
        r.patch_loader(LoadComposableNodes)
        r.attach(get_ros_node(context))
    except Exception as exc:  # noqa: BLE001 - Autoware must start with or without the button
        log.error(f"module restart not available: {type(exc).__name__}: {exc}")
        return []
    log.info("module restart ready")
    return [RegisterEventHandler(OnProcessStart(on_start=r.on_process_start))]
