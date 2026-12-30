#!/usr/bin/env python3
"""nero_module_watch: every expected Autoware module started, and is still up (launch fork switch NERO_MODULE_WATCH=1).

Started by autoware.launch.xml itself, so it runs with every Autoware launch (the launcher GUI, nero-car, a sim) and
stops with it. Its parent is the `ros2 launch` process, whose launch.log it reads as it grows.

Inputs: launch.log (loads, failed loads, process starts / deaths / respawns), the ROS graph every second (expected
nodes present; each start topic has a publisher), the expected topics (raw subscriptions: arrival times only, no
deserialisation), the operation mode and the speed (for the panel's one automatic restart).

The expected topics and the speed come about 250 times a second, and the check looks at them five times a second. So
no message wakes this process: each check first takes what has arrived since the last one (TakenAtTheCheck). A wake-up
costs about 1 ms here, because rclpy builds its whole wait set again for each.

Outputs: /nero/module_watch/status (std_msgs/String, JSON, transient local) on every change and every second;
~/.local/state/nero-module-watch/status.json (the panel reads it); events.jsonl and captures/ (launch lines, kernel
log, GPU processes, the nvgpu channel table) for every failure.

It never stops or slows the car (Ahmed 2026-12-21: "dont enforce a stop but add a very clear message"): it is not in
Autoware's diagnostic graph, so nothing here can start an MRM. The bridge refuses a NEW Auto engage while
status.engage_ok is false and shows the message + the Restart button. Its one action, with NERO_MODULE_AUTO_RELOAD=1:
a GPU module refused at start (CUDA busy) is loaded once more, through launch_restarter.py.
"""
from __future__ import annotations

import json
import os
import signal
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy  # noqa: E402
from rclpy.callback_groups import CallbackGroup  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from launch_restarter import CMD_TOPIC, RESULT_TOPIC  # noqa: E402
from modcheck import Expected  # noqa: E402
from watch_core import WatchCore, find_launch_log  # noqa: E402

HELD = 20                    # messages kept between two checks where the rate counts: 2 s of a 10 Hz output
OP_MODE_NAMES = {0: "UNKNOWN", 1: "STOP", 2: "AUTONOMOUS", 3: "LOCAL", 4: "REMOTE"}


class TakenAtTheCheck(CallbackGroup):
    """Subscriptions the executor neither waits for nor runs: on_timer takes their messages itself (take_waiting)."""

    def can_execute(self, _entity):
        return False

    def beginning_execution(self, _entity):
        return False

    def ending_execution(self, _entity):
        pass


def held(depth: int) -> QoSProfile:
    """qos_profile_sensor_data (it fits every publisher) with another depth."""
    return QoSProfile(depth=depth, durability=DurabilityPolicy.VOLATILE, reliability=ReliabilityPolicy.BEST_EFFORT)


def take_waiting(sub, depth: int) -> list:
    """The messages that wait in a subscription, oldest first: at most its depth, so a fast publisher cannot hold us."""
    out = []
    while len(out) < depth:
        with sub.handle:
            got = sub.handle.take_message(sub.msg_type, sub.raw)
        if got is None:
            break
        out.append(got[0])
    return out


class ModuleWatch(Node):
    def __init__(self):
        super().__init__("nero_module_watch")
        expected_path = self.declare_parameter("expected", "").value
        log_path = self.declare_parameter("launch_log", "").value
        self.period = float(self.declare_parameter("period_s", 0.2).value)
        self.x = Expected.load(expected_path)
        self.core = None
        self.log_path = log_path or None
        self.ppid = os.getppid()
        self.pub = self.create_publisher(
            String, "/nero/module_watch/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        # NERO_MODULE_AUTO_RELOAD=1: a GPU module refused at start is loaded once more by launch_restarter.py
        self.auto_reload = os.environ.get("NERO_MODULE_AUTO_RELOAD", "0") == "1"
        self.cmd_pub = self.create_publisher(String, CMD_TOPIC, 10)
        self.create_subscription(String, RESULT_TOPIC, self.on_result, 10)
        self._last_key = None
        self._n = 0
        self._at_check = TakenAtTheCheck()
        self._topic_subs = []            # (topic, subscription, depth)
        self._speed_sub = None
        self.create_timer(self.period, self._timer_guarded)
        self._vehicle_subs()

    def on_result(self, msg):
        try:
            doc = json.loads(msg.data)
        except ValueError:
            return
        if self.core is not None and isinstance(doc, dict):
            self.core.reload_result(doc)

    def _vehicle_subs(self):
        try:
            from autoware_adapi_v1_msgs.msg import OperationModeState
            self.create_subscription(
                OperationModeState, "/api/operation_mode/state",
                lambda m: self.core and self.core.set_vehicle(op_mode=OP_MODE_NAMES.get(m.mode, str(m.mode))),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        except ImportError:
            self.get_logger().warning("autoware_adapi_v1_msgs missing: no operation mode (no automatic restart)")
        try:
            from autoware_vehicle_msgs.msg import VelocityReport
            self._speed_sub = self.create_subscription(VelocityReport, "/vehicle/status/velocity_status", self._not_called,
                                                       held(1), callback_group=self._at_check)
        except ImportError:
            self.get_logger().warning("autoware_vehicle_msgs missing: no speed (no automatic restart)")

    def _not_called(self, _msg):
        """rclpy wants a callback; TakenAtTheCheck never lets it run."""

    def _take_messages(self):
        for name, sub, depth in self._topic_subs:
            for _msg in take_waiting(sub, depth):
                self.core.topic_arrived(name)
        if self._speed_sub is not None:
            for m in take_waiting(self._speed_sub, 1):
                self.core.set_vehicle(speed=float(m.longitudinal_velocity))

    def _topic_watch(self):
        """Raw subscriptions (no deserialisation) to each expected topic, typed from the graph once it shows."""
        have = {s[0] for s in self._topic_subs}
        types = dict(self.get_topic_names_and_types())
        from rosidl_runtime_py.utilities import get_message
        for tp in self.x.topics:
            name = tp["name"]
            if name in have or name not in types:
                continue
            try:
                cls = get_message(types[name][0])
            except (AttributeError, ModuleNotFoundError, ValueError):
                continue
            depth = HELD if tp.get("min_hz") else 1      # without a rate to count, the newest one says it all
            sub = self.create_subscription(cls, name, self._not_called, held(depth), raw=True,
                                           callback_group=self._at_check)
            self._topic_subs.append((name, sub, depth))

    def _timer_guarded(self):
        """One bad cycle must not end the check: a dead watcher blocks every new Auto engage."""
        try:
            self.on_timer()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[MODULES] check cycle failed: {type(exc).__name__}: {exc}",
                                    throttle_duration_sec=10.0)

    def on_timer(self):
        if self.core is None:
            path = self.log_path or find_launch_log(self.ppid)
            if not path:
                if self._n % 25 == 0:
                    self.get_logger().warning(f"no launch.log for launch pid {self.ppid} yet")
                self._n += 1
                return
            self.core = WatchCore(self.x, path, auto_reload=self.auto_reload)
            self.get_logger().info(f"watching {path}: {len(self.x.nodes)} nodes, "
                                   f"{sum(self.x.procs.values())} processes, {len(self.x.topics)} topics")
        self._n += 1
        self._take_messages()
        if self._n % max(1, int(1.0 / self.period)) == 0:       # the graph once a second
            names = {(ns.rstrip("/") + "/" + n) if ns != "/" else "/" + n
                     for n, ns in self.get_node_names_and_namespaces()}
            pubs = {n: self.count_publishers(n)
                    for tp in self.x.topics for n in (tp["name"], tp.get("input")) if n}
            self.core.graph(names, pubs)
            if len(self._topic_subs) < len(self.x.topics):
                self._topic_watch()
        doc = self.core.step()
        cmd = self.core.next_reload()
        if cmd:
            self.get_logger().warning(f"[MODULES] loading {cmd['module']} once more")
            self.cmd_pub.publish(String(data=json.dumps(cmd)))
        key = (doc["phase"], doc["up"], doc["engage_ok"], doc["why"], doc["failures_all"], doc["n_warnings"])
        if key != self._last_key or self._n % max(1, int(1.0 / self.period)) == 0:
            if key != self._last_key:
                # one call site per severity: rclpy refuses a call site that changes its severity
                text = f"[MODULES] {doc['phase']} {doc['up']}/{doc['expected']} {doc['why']}"
                if doc["phase"] == "FAILED":
                    self.get_logger().error(text)
                else:
                    self.get_logger().info(text)
            self._last_key = key
            self.pub.publish(String(data=json.dumps(doc)))

    def stopping(self):
        if self.core is not None:
            self.core.begin_stop()
            doc = self.core.step()
            self.pub.publish(String(data=json.dumps(doc)))


def main():
    rclpy.init(args=sys.argv)
    node = ModuleWatch()
    stop = {"now": False}

    def on_signal(_sig, _frm):
        stop["now"] = True

    # A Stop sends SIGINT to the whole launch group: from here on nothing counts as a failure.
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        while rclpy.ok() and not stop["now"]:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.stopping()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
