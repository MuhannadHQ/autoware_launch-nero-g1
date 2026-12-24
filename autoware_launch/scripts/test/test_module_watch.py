"""Tests of the module check (no ROS): python3 -m pytest scripts/test/test_module_watch.py

The launch lines are real ones from nero-jetson's launch.logs (12-21), shortened.
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from launchlog import cmd_identity, parse_line  # noqa: E402
from modcheck import Expected, ModuleCheck  # noqa: E402
from watch_core import WatchCore  # noqa: E402

T0 = 1797877727.0
CP = "/perception/object_recognition/detection/centerpoint/lidar_centerpoint"
OGM = "/perception/occupancy_grid_map/occupancy_grid_map_node"
BPP = "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner"


def L(dt, text):
    return f"{T0 + dt:.7f} {text}"


def loaded(dt, node, cont="pointcloud_container"):
    return L(dt, f"[INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '{node}' in container '{cont}'")


def failed(dt, short, cont="pointcloud_container"):
    return L(dt, f"[ERROR] [launch_ros.actions.load_composable_nodes]: Failed to load node '{short}' of type "
                 f"'autoware::lidar_centerpoint::LidarCenterPointNode' in container '{cont}': Component constructor threw "
                 f"an exception: cudaErrorDevicesUnavailable (46)@cuda_utils.hpp#L80: CUDA-capable device(s) is/are busy")


def started(dt, label, pid):
    return L(dt, f"[INFO] [{label}]: process started with pid [{pid}]")


def died(dt, label, pid, rc, node="", ns=""):
    extra = f" -r __node:={node} -r __ns:={ns}" if node else ""
    return L(dt, f"[ERROR] [{label}]: process has died [pid {pid}, exit code {rc}, cmd '/opt/ros/humble/lib/x/{label.rsplit('-', 1)[0]} --ros-args{extra} -p use_sim_time:=False'].")


def finished(dt, label, pid):
    return L(dt, f"[INFO] [{label}]: process has finished cleanly [pid {pid}]")


def expected(**kw):
    nodes = {CP: "pointcloud_container", OGM: "pointcloud_container",
             BPP: "/planning/scenario_planning/lane_driving/behavior_planning/behavior_planning_container"}
    procs = {"component_container_mt": 2, "xsens_mti_node": 1, "autoware_tensorrt_yolox_node_exe": 1, "usb2_hub": 1}
    return Expected(nodes, procs, respawn={"xsens_mti_node"}, oneshot={"usb2_hub"},
                    gpu={CP, OGM, "autoware_tensorrt_yolox_node_exe"}, start_timeout_s=240, **kw)


START = [started(56, "component_container_mt-1", 100), started(56, "component_container_mt-72", 101),
         started(56, "xsens_mti_node-41", 102), started(56, "autoware_tensorrt_yolox_node_exe-60", 103),
         started(56, "usb2_hub-32", 104), finished(60, "usb2_hub-32", 104)]
LOADS = [loaded(70, BPP, "/planning/scenario_planning/lane_driving/behavior_planning/behavior_planning_container"),
         loaded(118, CP), loaded(119, OGM)]


def run(lines, x=None, until=None):
    mc = ModuleCheck(x or expected(), T0)
    for i, line in enumerate(lines):
        ev = parse_line(line, i)
        if ev is not None:
            mc.feed(ev)
            mc.tick(ev.t)
    if until is not None:
        mc.tick(T0 + until)
    return mc


# -- the parser -----------------------------------------------------------
def test_parse_shapes():
    assert parse_line(loaded(1, CP)).kind == "loaded"
    e = parse_line(failed(1, "lidar_centerpoint"))
    assert e.kind == "load_failed" and e["node"] == "lidar_centerpoint" and "cudaError" in e["why"]
    assert parse_line(started(1, "xsens_mti_node-41", 5))["pid"] == "5"
    d = parse_line(died(1, "component_container_mt-72", 9, -11, "behavior_planning_container", "/planning/x"))
    assert d.kind == "died" and d["rc"] == "-11"
    assert cmd_identity(d["cmd"]) == {"exe": "component_container_mt", "node": "behavior_planning_container",
                                      "ns": "/planning/x"}
    assert parse_line(L(1, "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)")).kind == "user_stop"
    assert parse_line(L(1, "[control_evaluator-80] [INFO] [1797878217.28] [rclcpp]: signal_handler(SIGINT/SIGTERM)")).kind == "signal_got"
    assert parse_line(L(1, "[component_container_mt-78] [INFO] [1.0] [control.vehicle_cmd_gate]: The operation mode is changed")) is None


# -- start ----------------------------------------------------------------
def test_good_start_is_ready_with_count():
    mc = run(START + LOADS[:1])
    s = mc.status()
    assert s["phase"] == "LAUNCHING" and s["up"] == 6 and s["expected"] == 8 and not s["engage_ok"]
    assert "6 of 8" in s["why"]
    mc = run(START + LOADS)
    assert mc.status()["phase"] == "READY" and mc.status()["engage_ok"] and mc.status()["why"] == ""


def test_centerpoint_cuda_failure_fails_at_once_and_is_restartable():
    mc = run(START + LOADS[:1] + [failed(76, "lidar_centerpoint"), loaded(119, OGM)])
    s = mc.status()
    assert s["phase"] == "FAILED" and not s["engage_ok"]
    f = s["failures"][0]
    assert f["kind"] == "load_failed" and f["module"] == CP and f["gpu"] and f["during"] == "start"
    assert "lidar_centerpoint" in s["why"] and s["restartable"]


def test_yolox_exit_0_at_start_is_a_gpu_failure():
    # camera0 YOLOX: "GPU 0 does not exist or is not suitable" -> rclcpp::shutdown() -> exit 0 (12-21 21:30:01)
    mc = run(START + LOADS[:1] + [finished(74, "autoware_tensorrt_yolox_node_exe-60", 103)] + LOADS[1:])
    s = mc.status()
    assert s["phase"] == "FAILED" and s["failures"][0]["kind"] == "exited" and s["restartable"]


def test_oneshot_exit_is_normal():
    assert run(START + LOADS).status()["phase"] == "READY"


def test_lost_load_answer_node_alive_in_graph_is_ready_with_warning():
    # 12-17 14:22: "failed to send response ... load_node (timeout)": behavior_path_planner ran, no Loaded line
    mc = ModuleCheck(expected(), T0)
    for i, line in enumerate(START + LOADS[1:]):
        mc.feed(parse_line(line, i))
    mc.set_graph({BPP, CP, OGM}, T0 + 120)
    mc.tick(T0 + 120)
    s = mc.status()
    assert s["phase"] == "READY" and any(w["kind"] == "answer_lost" for w in s["warnings"])


def test_never_loaded_fails_at_the_start_limit_not_before():
    mc = run(START + LOADS[1:], until=239)            # 11-03 12:07: behavior planner never loaded, no ERROR
    assert mc.status()["phase"] == "LAUNCHING"
    mc.tick(T0 + 240)
    s = mc.status()
    assert s["phase"] == "FAILED" and s["failures"][0]["kind"] == "timeout"
    assert "behavior_path_planner" in s["failures"][0]["module"]


def test_slow_good_start_of_166_s_is_not_a_failure():
    late = [loaded(166, BPP, "/planning/scenario_planning/lane_driving/behavior_planning/behavior_planning_container")]
    assert run(START + LOADS[1:] + late, until=200).status()["phase"] == "READY"


# -- mid-run --------------------------------------------------------------
def test_container_crash_mid_run():
    lines = START + LOADS + [died(1906, "component_container_mt-72", 101, -11, "behavior_planning_container",
                                  "/planning/scenario_planning/lane_driving/behavior_planning")]
    s = run(lines).status()
    assert s["phase"] == "FAILED" and not s["engage_ok"]
    f = s["failures"][0]
    assert f["kind"] == "crash" and f["during"] == "run" and "behavior_planning_container" in f["module"]
    assert "SIGSEGV" in f["why"] and f["group"] == "planning" and not s["restartable"]


def test_single_respawn_blocks_until_settled_then_clears():
    lines = START + LOADS + [died(500, "xsens_mti_node-41", 102, 255, "xsens_mti_node", "/sensing/gnss"),
                             started(500.5, "xsens_mti_node-41", 110)]
    mc = run(lines)
    assert mc.status()["phase"] == "FAILED" and mc.status()["failures"][0]["kind"] == "restarting"
    mc.tick(T0 + 506)
    assert mc.status()["phase"] == "READY" and mc.status()["n_warnings"] >= 2


def test_respawn_loop_fails():
    lines = list(START + LOADS)
    for k in range(6):                                 # 11-26 IMU lost on USB: a respawn every ~2 s
        lines += [died(500 + 2 * k, "xsens_mti_node-41", 200 + k, 255, "xsens_mti_node", "/sensing/gnss"),
                  started(500.1 + 2 * k, "xsens_mti_node-41", 300 + k)]
    s = run(lines).status()
    assert s["phase"] == "FAILED" and any(f["kind"] == "respawn_loop" for f in s["failures"])


def test_stop_deaths_never_count():
    lines = START + LOADS + [L(800, "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)"),
                             died(805, "component_container_mt-72", 101, -11, "behavior_planning_container", "/p"),
                             died(806, "xsens_mti_node-41", 102, -2)]
    mc = run(lines)
    assert mc.status()["phase"] == "STOPPING" and mc.failures == []


def test_node_gone_from_graph_after_ready():
    mc = run(START + LOADS)
    mc.set_graph({BPP, OGM}, T0 + 300)                 # CenterPoint unloaded from its container
    mc.tick(T0 + 300)
    assert mc.status()["phase"] == "READY"             # one look is not enough (graph jitter)
    mc.tick(T0 + 306)
    s = mc.status()
    assert s["phase"] == "FAILED" and s["failures"][0]["kind"] == "node_gone"
    mc.set_graph({BPP, OGM, CP}, T0 + 307)
    mc.tick(T0 + 307)
    assert mc.status()["phase"] == "READY"


# -- the watcher core with a growing launch.log -----------------------------
class Clock:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


def test_watch_core_tails_and_checks_topics():
    topics = [{"name": "/perception/object_recognition/detection/centerpoint/objects", "module": "lidar_centerpoint",
               "group": "perception", "ready": True, "timeout_s": 2.0},
              {"name": "/control/command/control_cmd", "module": "vehicle_cmd_gate", "group": "control",
               "timeout_s": 2.0}]
    x = expected(topics=topics)
    with tempfile.TemporaryDirectory() as d:
        log = os.path.join(d, "launch.log")
        with open(log, "w") as f:
            f.write(L(0, "[INFO] [launch]: All log files can be found below /x") + "\n")
        clk = Clock(T0 + 1)
        w = WatchCore(x, log, own_pid=999999, state_dir=os.path.join(d, "state"), clock=clk, capture=False)
        assert w.step()["phase"] == "LAUNCHING"
        with open(log, "a") as f:
            f.write("\n".join(START + LOADS) + "\n" + L(119, "[INFO] [launch_ros.actions.load_comp"))  # half a line
        clk.t = T0 + 120
        w.graph({CP, OGM, BPP}, {topics[0]["name"]: 0})
        s = w.step()
        assert s["phase"] == "LAUNCHING" and "lidar_centerpoint" not in s["why"]   # no publisher yet
        w.graph({CP, OGM, BPP}, {topics[0]["name"]: 1})
        s = w.step()
        assert s["phase"] == "READY" and s["engage_ok"]
        assert json.load(open(os.path.join(d, "state", "status.json")))["phase"] == "READY"
        w.topic_arrived(topics[1]["name"])               # armed
        clk.t += 1.0
        assert w.step()["phase"] == "READY"
        for _ in range(14):                             # control_cmd silent > 3.5 s, at the node's own pace
            clk.t += 0.2
            s = w.step()
        assert s["phase"] == "FAILED" and s["failures"][0]["kind"] == "topic_silent"
        w.topic_arrived(topics[1]["name"])
        assert w.step()["phase"] == "READY"
        w.set_vehicle(op_mode="STOP", speed=0.0)
        clk.t += 4
        w.set_vehicle(speed=0.0)
        assert w.step()["vehicle"]["still_s"] == 4.0
        w.begin_stop()
        with open(log, "a") as f:
            f.write("\n" + died(900, "component_container_mt-72", 101, -11, "b", "/p") + "\n")
        assert w.step()["phase"] == "STOPPING"


def test_ready_waits_for_the_graph():
    """The log can say every module loaded before the watcher's first graph read: READY must still wait for the
    ready topics' publishers (smoke test 12-21 23:2x: READY at once, with no graph read)."""
    topics = [{"name": "/perception/object_recognition/detection/centerpoint/objects", "module": "lidar_centerpoint",
               "group": "perception", "ready": True, "timeout_s": 2.0}]
    with tempfile.TemporaryDirectory() as d:
        log = os.path.join(d, "launch.log")
        with open(log, "w") as f:
            f.write("\n".join(START + LOADS) + "\n")
        clk = Clock(T0 + 120)
        w = WatchCore(expected(topics=topics), log, own_pid=999999, state_dir=os.path.join(d, "s"), clock=clk,
                      capture=False)
        s = w.step()
        assert s["phase"] == "LAUNCHING"
        w.graph({CP, OGM, BPP}, {topics[0]["name"]: 1})
        assert w.step()["phase"] == "READY"


# -- one module restarted alone (launch_restarter.py), the automatic reload, slow topics ---------------------------
RESPAWNING = "[INFO] [nero_module_restarter]: respawning 'autoware_tensorrt_yolox_node_exe-60'"


def feed(mc, lines):
    for i, l in enumerate(lines):
        e = parse_line(l, i)
        if e:
            mc.feed(e)
            mc.tick(e.t)


def test_reloaded_module_clears_its_failure():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), loaded(61, BPP), failed(62, "lidar_centerpoint")])
    assert mc.phase == "FAILED" and mc.status()["restartable"]
    feed(mc, [loaded(80, CP)])
    assert mc.phase == "READY" and mc.status()["engage_ok"] and not mc.status()["failures"]


def test_reload_that_fails_again_stays_failed():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), loaded(61, BPP), failed(62, "lidar_centerpoint"), failed(80, "lidar_centerpoint")])
    assert mc.phase == "FAILED" and len(mc.active_failures()) == 1     # live 12-22 01:19: "CenterPoint, CenterPoint"


def test_respawned_process_clears_after_it_settled():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), loaded(61, BPP), loaded(62, CP)])
    assert mc.phase == "READY" and mc.status()["up"] == mc.status()["expected"]
    feed(mc, [died(100, "autoware_tensorrt_yolox_node_exe-60", 103, -11, "yolox", "/perception")])
    s = mc.status()
    assert mc.phase == "FAILED" and s["up"] == s["expected"] - 1
    feed(mc, [L(110, RESPAWNING), started(110.1, "autoware_tensorrt_yolox_node_exe-185", 200)])
    mc.tick(T0 + 112)
    assert mc.phase == "FAILED"                 # not trusted before it has run 5 s
    mc.tick(T0 + 116)
    s = mc.status()
    assert mc.phase == "READY" and s["up"] == s["expected"]


def test_respawned_process_that_dies_again_is_one_failure():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), loaded(61, BPP), loaded(62, CP),
                      died(100, "autoware_tensorrt_yolox_node_exe-60", 103, -11, "yolox", "/perception"),
                      L(110, RESPAWNING), started(110.1, "autoware_tensorrt_yolox_node_exe-185", 200),
                      died(112, "autoware_tensorrt_yolox_node_exe-185", 200, -11, "yolox", "/perception")])
    mc.tick(T0 + 200)
    assert mc.phase == "FAILED" and len(mc.active_failures()) == 1


def test_a_dead_container_takes_its_modules_off_the_count():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), loaded(61, BPP), loaded(62, CP)])
    ns = "/planning/scenario_planning/lane_driving/behavior_planning"
    feed(mc, [died(100, "component_container_mt-72", 101, -11, "behavior_planning_container", ns)])
    s = mc.status()
    assert s["up"] == s["expected"] - 2         # the container and its behavior_path_planner


def core_at_start(auto=True):
    d = tempfile.mkdtemp()
    log = os.path.join(d, "launch.log")
    open(log, "w").close()
    ck = Clock(T0)
    c = WatchCore(expected(), log, t_launch=T0, own_pid=1, state_dir=os.path.join(d, "s"), clock=ck, capture=False,
                  auto_reload=auto)

    def put(*lines):
        with open(log, "a") as f:
            f.write("\n".join(lines) + "\n")
    return c, ck, put


def test_auto_reload_waits_for_the_rest_then_asks_once():
    c, ck, put = core_at_start()
    put(*START, loaded(60, OGM), failed(62, "lidar_centerpoint"))
    ck.t = T0 + 70
    s = c.step()
    assert c.next_reload() is None              # behavior_path_planner is still loading
    assert s["phase"] == "FAILED" and s["reloading"] and not s["restartable"]   # the panel waits
    put(loaded(75, BPP))
    ck.t = T0 + 76
    c.step()
    cmd = c.next_reload()
    assert cmd and cmd["module"] == CP and cmd["id"].startswith("auto-")
    assert c.next_reload() is None and c.step()["reloading"]
    c.reload_result({"id": cmd["id"], "state": "running"})
    assert c.step()["reloading"]
    put(loaded(90, CP))
    c.reload_result({"id": cmd["id"], "state": "ok"})
    ck.t = T0 + 91
    s = c.step()
    assert s["phase"] == "READY" and not s["reloading"] and c.next_reload() is None


def test_auto_reload_failed_again_hands_over_to_the_panel():
    c, ck, put = core_at_start()
    put(*START, loaded(60, OGM), loaded(61, BPP), failed(62, "lidar_centerpoint"))
    ck.t = T0 + 70
    c.step()
    cmd = c.next_reload()
    put(failed(75, "lidar_centerpoint"))
    c.reload_result({"id": cmd["id"], "state": "failed", "msg": "busy"})
    ck.t = T0 + 80
    s = c.step()
    assert s["phase"] == "FAILED" and s["restartable"] and not s["reloading"] and c.next_reload() is None


def test_auto_reload_off_never_in_auto_never_moving_never_mid_run():
    for auto, mode, speed in ((False, "STOP", 0.0), (True, "AUTONOMOUS", 0.0), (True, "STOP", 0.5)):
        c, ck, put = core_at_start(auto)
        put(*START, loaded(60, OGM), loaded(61, BPP), failed(62, "lidar_centerpoint"))
        ck.t = T0 + 70
        c.set_vehicle(op_mode=mode, speed=speed)
        c.step()
        assert c.next_reload() is None
    c, ck, put = core_at_start()
    put(*START, loaded(60, OGM), loaded(61, BPP), loaded(62, CP))
    ck.t = T0 + 70
    c.graph({CP, OGM, BPP}, {})
    assert c.step()["phase"] == "READY"
    put(died(100, "autoware_tensorrt_yolox_node_exe-60", 103, -11, "yolox", "/perception"))
    ck.t = T0 + 110
    c.graph({CP, OGM, BPP}, {})
    assert c.step()["phase"] == "FAILED" and c.next_reload() is None   # after READY only a person restarts


def test_slow_topic():
    c, ck, put = core_at_start()
    c.x.topics = [{"name": "/cp", "module": "lidar_centerpoint", "ready": True, "timeout_s": 3.0, "min_hz": 5}]
    put(*START, loaded(60, OGM), loaded(61, BPP), loaded(62, CP))
    g = lambda: c.graph({CP, OGM, BPP}, {"/cp": 1})  # noqa: E731
    ck.t = T0 + 70
    g()
    assert c.step()["phase"] == "READY"
    for i in range(400):                         # 10 Hz for 40 s
        ck.t += 0.1
        c.topic_arrived("/cp")
        g()
        assert c.step()["phase"] == "READY", i
    for i in range(30):                          # 2 Hz: never silent for 3 s, but slow
        ck.t += 0.5
        c.topic_arrived("/cp")
        g()
        s = c.step()
    assert s["phase"] == "FAILED" and s["failures"][0]["kind"] == "topic_slow", s["failures"]
    for i in range(120):
        ck.t += 0.1
        c.topic_arrived("/cp")
        g()
        s = c.step()
    assert s["phase"] == "READY"


def test_a_restart_during_the_start_does_not_end_the_start():
    """Live trial 12-21 23:38: xsens_mti_node restarted at +66 s with 96 of 168 up; FAILED there would have let the
    cameras start in the middle of the GPU modules' loading."""
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + [loaded(60, OGM), died(66, "xsens_mti_node-41", 102, 255, "xsens", "/sensing")])
    assert mc.tick(T0 + 66.5) == "LAUNCHING" and not mc.status()["engage_ok"]
    feed(mc, [started(67, "xsens_mti_node-41", 110), loaded(70, BPP), loaded(71, CP)])
    assert mc.phase in ("FAILED", "LAUNCHING") and not mc.status()["engage_ok"]    # until it ran 5 s
    assert mc.tick(T0 + 80) == "READY"
    mc = ModuleCheck(expected(), T0)             # but not back in time is a failure, at start too
    feed(mc, START + [died(66, "xsens_mti_node-41", 102, 255, "xsens", "/sensing")])
    assert mc.tick(T0 + 80) == "FAILED"


# -- findings of the safety review (evidence/safety_review_1221.md) ----------------------------------------------
def sig(dt, label):
    return L(dt, f"[{label}] [INFO] [{T0 + dt:.6f}] [rclcpp]: signal_handler(SIGINT/SIGTERM)")


ALL_UP = [loaded(60, OGM), loaded(61, BPP), loaded(62, CP)]


def test_one_node_killed_by_hand_is_not_a_stop():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + ALL_UP + [sig(100, "autoware_tensorrt_yolox_node_exe-60"),
                               finished(100.5, "autoware_tensorrt_yolox_node_exe-60", 103)])
    assert mc.stop_t is None and mc.phase == "READY"      # held: is this the first death of a Stop?
    mc.tick(T0 + 105)
    assert mc.phase == "FAILED" and mc.active_failures()[0]["kind"] == "exited"


def test_a_stop_signals_everyone_and_raises_nothing():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + ALL_UP + [sig(100, "autoware_tensorrt_yolox_node_exe-60"),
                               died(100.1, "autoware_tensorrt_yolox_node_exe-60", 103, -2, "yolox", "/perception"),
                               sig(100.2, "component_container_mt-1"), sig(100.3, "xsens_mti_node-41"),
                               died(100.9, "component_container_mt-1", 100, -11)])
    mc.tick(T0 + 130)
    assert mc.phase == "STOPPING" and not mc.failures


def test_the_watcher_is_not_one_of_the_modules():
    mc = ModuleCheck(expected(), T0)
    feed(mc, START + ALL_UP + [started(56, "nero_module_watch.py-90", 300), died(80, "nero_module_watch.py-90", 300, 1),
                               started(81, "nero_module_watch.py-90", 301)])
    assert mc.phase == "READY" and not mc.failures


def topic_core(*topics, late=False):
    c, ck, put = core_at_start()
    c.x.topics = list(topics)
    put(*START, *ALL_UP)
    ck.t = T0 + 70
    pubs = {t["name"]: 1 for t in topics}

    def run(seconds, *flowing, pubs=pubs):
        for _ in range(int(seconds / 0.2)):
            ck.t += 0.2
            for n in flowing:
                c.topic_arrived(n)
            c.graph({CP, OGM, BPP}, pubs)
            s = c.step()
        return s
    return c, ck, run


def test_loaded_but_never_publishes():
    """CUDA context lost between load and first output: silence counted only for topics seen once."""
    c, ck, run = topic_core({"name": "/cp", "module": "lidar_centerpoint", "ready": True, "timeout_s": 3.0,
                             "needs": ["/ogm", "/loc"]},
                            {"name": "/ogm", "module": "occupancy_grid_map_node"}, {"name": "/loc", "module": "ekf"})
    assert run(60, "/ogm")["phase"] == "READY"            # not localized: CenterPoint has nothing to do yet
    assert run(10, "/ogm", "/loc")["phase"] == "READY"
    s = run(10, "/ogm", "/loc")
    assert s["phase"] == "FAILED" and s["failures"][0]["module"] == "lidar_centerpoint" and "since it loaded" in s["why"]
    assert run(2, "/ogm", "/loc", "/cp")["phase"] == "READY"


def test_cameras_off_names_the_camera():
    c, ck, run = topic_core({"name": "/rois", "module": "camera0 tensorrt_yolox", "timeout_s": 4.0, "input": "/img"})
    on, off = {"/rois": 1, "/img": 1}, {"/rois": 1, "/img": 0}
    assert run(20, pubs=off)["phase"] == "READY"          # before the cameras ever ran
    assert run(5, "/rois", pubs=on)["phase"] == "READY"
    assert run(6, pubs=off)["failures"][0]["kind"] == "no_input"
    assert run(6, pubs=on)["failures"][0]["kind"] == "topic_silent"
    assert run(2, "/rois", pubs=on)["phase"] == "READY"


def test_control_cmd_only_counts_in_autonomous():
    c, ck, run = topic_core({"name": "/cmd", "module": "vehicle_cmd_gate", "timeout_s": 3.0, "modes": ["AUTONOMOUS"]})
    c.set_vehicle(op_mode="LOCAL")
    run(3, "/cmd")
    assert run(20)["phase"] == "READY"
    c.set_vehicle(op_mode="AUTONOMOUS")
    assert run(2)["phase"] == "READY"                     # just switched: give it its time
    assert run(4)["phase"] == "FAILED"


def test_a_stall_of_the_watcher_is_not_silence():
    c, ck, run = topic_core({"name": "/loc", "module": "ekf", "timeout_s": 3.0})
    run(5, "/loc")
    ck.t += 6.0                                           # CPU full: neither the timer nor the callbacks ran
    assert c.step()["phase"] == "READY"
    assert run(2)["phase"] == "READY"
    assert run(3)["phase"] == "FAILED"                    # and really silent is still found


def test_each_launch_has_its_own_status_file():
    c, ck, put = core_at_start()
    put(*START, *ALL_UP)
    ck.t = T0 + 70
    c.step()
    own = os.path.join(c.state_dir, f"status-{os.getpgid(os.getppid())}.json")
    assert json.load(open(own))["launch_pgid"] == os.getpgid(os.getppid())
    dead = os.path.join(c.state_dir, "status-999999999.json")
    open(dead, "w").write("{}")
    WatchCore(expected(), c.launch_log, t_launch=T0, own_pid=1, state_dir=c.state_dir, clock=ck, capture=False)
    assert os.path.exists(own) and not os.path.exists(dead)


def test_a_watcher_that_comes_back_mid_run_starts_nothing():
    d = tempfile.mkdtemp()
    log = os.path.join(d, "launch.log")
    open(log, "w").write("\n".join(START + [loaded(60, OGM), loaded(61, BPP), failed(62, "lidar_centerpoint")]) + "\n")
    ck = Clock(T0 + 3000)
    c = WatchCore(expected(), log, t_launch=T0, own_pid=1, state_dir=os.path.join(d, "s"), clock=ck, capture=False,
                  auto_reload=True)
    s = c.step()
    ck.t += 10
    s = c.step()
    assert s["phase"] == "FAILED" and not s["restartable"] and not s["reloading"] and c.next_reload() is None


CAR_LIST = os.path.join(HERE, "..", "..", "config", "nero", "expected_modules.yaml")
ROIS0 = "/perception/object_recognition/detection/rois0"
CP_OUT = "/perception/object_recognition/detection/centerpoint/objects"


def test_camera0_detector_without_its_gpu_is_started_again_by_itself():
    """12-22 19:21, 12-23 12:48 and 13:51, 12-24 16:13: camera0's YOLOX ends by itself at start ("GPU 0 does not
    exist"). A started process counts as up, so READY's time was set without it and no reload was allowed any more.
    Its output has a publisher only once it has the GPU: with the car's own topic list the start is not over before."""
    topics = [t for t in Expected.load(CAR_LIST).topics if t["name"] in (ROIS0, CP_OUT)]
    assert len(topics) == 2
    for quits, last_up in ((74, 119), (125, 119)):          # before / after the last module is up
        d = tempfile.mkdtemp()
        log = os.path.join(d, "launch.log")
        open(log, "w").close()
        ck = Clock(T0)
        c = WatchCore(expected(topics=topics), log, t_launch=T0, own_pid=1, state_dir=os.path.join(d, "s"), clock=ck,
                      capture=False, auto_reload=True)
        lines = sorted([(float(x.split()[0]) - T0, x) for x in
                        START + LOADS + [finished(quits, "autoware_tensorrt_yolox_node_exe-60", 103)]])
        asked, s = [], None
        for dt in range(1, 160):
            ck.t = T0 + dt
            with open(log, "a") as f:
                while lines and lines[0][0] <= dt:
                    f.write(lines.pop(0)[1] + "\n")
                if asked and dt == asked[0] + 1:            # launch gives the new process a new number, as on the car
                    f.write(L(dt, RESPAWNING) + "\n" + started(dt, "autoware_tensorrt_yolox_node_exe-86", 200) + "\n")
            has_gpu = bool(asked) and dt >= asked[0] + 3
            c.graph({CP, OGM, BPP} if dt >= last_up else {BPP}, {CP_OUT: int(dt >= last_up), ROIS0: int(has_gpu)})
            s = c.step()
            cmd = c.next_reload()
            if cmd:
                assert cmd["module"] == "autoware_tensorrt_yolox_node_exe-60"
                asked.append(dt)
                c.reload_result({"id": cmd["id"], "state": "ok"})
            assert s["phase"] != "READY" or has_gpu         # never READY without the detector
        assert len(asked) == 1 and asked[0] <= max(quits, last_up) + 4, (quits, asked)
        assert s["phase"] == "READY" and s["engage_ok"] and not s["failures"], (quits, s["why"])


def test_a_start_with_the_cameras_off_still_gets_ready():
    """The detector's publisher is there without a picture: no camera must not hold the start."""
    topics = [t for t in Expected.load(CAR_LIST).topics if t["name"] in (ROIS0, CP_OUT)]
    d = tempfile.mkdtemp()
    log = os.path.join(d, "launch.log")
    with open(log, "w") as f:
        f.write("\n".join(START + LOADS) + "\n")
    ck = Clock(T0 + 120)
    c = WatchCore(expected(topics=topics), log, t_launch=T0, own_pid=1, state_dir=os.path.join(d, "s"), clock=ck,
                  capture=False, auto_reload=True)
    c.graph({CP, OGM, BPP}, {CP_OUT: 1, ROIS0: 1})
    assert c.step()["phase"] == "READY" and c.next_reload() is None
