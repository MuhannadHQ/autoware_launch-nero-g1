#!/usr/bin/env python3
"""Live test of how nero_module_watch.py receives its topics (needs ROS; not part of the pytest run).

A small made-up stack publishes the seven expected topics at the car's rates. The watcher must get READY, name a topic
that falls silent and one that gets slow, clear both, and must not wake up for every message.

  ROS_DOMAIN_ID=<a free one> python3 live_module_watch_topics.py [--scripts DIR]     # DIR: another version's scripts/
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.realpath(__file__))
P = "/perception/object_recognition/detection/"
TOPICS = {  # name: (Hz, bytes, the entry's other fields as in expected_modules.yaml)
    P + "centerpoint/objects": (10, 40000, {"ready": True, "timeout_s": 3.0, "min_hz": 5}),
    "/perception/occupancy_grid_map/map": (10, 160000, {"timeout_s": 3.0, "min_hz": 5}),
    P + "rois0": (10, 4000, {"ready": True, "timeout_s": 4.0}),
    P + "objects": (10, 40000, {"timeout_s": 3.0, "min_hz": 5}),
    "/localization/kinematic_state": (50, 700, {"timeout_s": 5.0}),
    "/control/command/control_cmd": (33, 100, {"timeout_s": 3.0}),
    "/vehicle/status/velocity_status": (100, 0, {"timeout_s": 3.0}),
}
SILENT, SLOW = P + "objects", P + "centerpoint/objects"
WAKE_LIMIT = 60          # the main thread's wake-ups a second: 5 checks and the 0.1 s of spin_once, with room


def stack():
    """The made-up stack: takes "topic hz" lines on stdin."""
    import threading
    import rclpy
    from autoware_vehicle_msgs.msg import VelocityReport
    from rclpy.node import Node
    from std_msgs.msg import String
    rclpy.init()
    n = Node("made_up_stack")
    hz = {t: float(v[0]) for t, v in TOPICS.items()}
    pubs = {t: n.create_publisher(VelocityReport if "velocity" in t else String, t, 1) for t in TOPICS}
    msgs = {t: VelocityReport() if "velocity" in t else String(data="x" * TOPICS[t][1]) for t in TOPICS}
    due = dict.fromkeys(TOPICS, time.monotonic())

    def orders():
        for line in sys.stdin:
            t, v = line.split()
            hz[t], due[t] = float(v), time.monotonic()
        os._exit(0)
    threading.Thread(target=orders, daemon=True).start()
    while True:
        now = time.monotonic()
        for t in TOPICS:
            if hz[t] and now >= due[t]:
                pubs[t].publish(msgs[t])
                due[t] = max(due[t] + 1 / hz[t], now - 0.1)
        time.sleep(0.002)


def usage(pid):
    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
    wakes = next(int(x.split()[1]) for x in open(f"/proc/{pid}/task/{pid}/status") if x.startswith("voluntary"))
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK"), wakes, time.monotonic()


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--scripts", default=os.path.dirname(HERE))
    a = a.parse_args()
    d = tempfile.mkdtemp(prefix="watchtest_")
    log, exp = os.path.join(d, "launch.log"), os.path.join(d, "expected.yaml")
    with open(exp, "w") as f:                      # JSON is YAML
        json.dump({"start_timeout_s": 240, "source": "live test", "nodes": [{"name": "/made_up_stack", "container": "c"}],
                   "topics": [{"name": t, "module": t, "group": "test", **v[2]}
                              for t, v in TOPICS.items()]}, f)
    with open(log, "w") as f:
        f.write(f"{time.time():.7f} [INFO] [launch_ros.actions.load_composable_nodes]: "
                "Loaded node '/made_up_stack' in container 'c'\n")
    fake = subprocess.Popen([sys.executable, os.path.realpath(__file__), "--stack"], stdin=subprocess.PIPE, text=True)
    watch = subprocess.Popen([sys.executable, os.path.join(a.scripts, "nero_module_watch.py"), "--ros-args", "-p",
                              f"expected:={exp}", "-p", f"launch_log:={log}"],
                             env={**os.environ, "NERO_MODULE_WATCH_DIR": d, "NERO_MODULE_AUTO_RELOAD": "0"},
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def doc():
        try:
            return json.load(open(os.path.join(d, "status.json")))
        except (OSError, ValueError):
            return {}

    def until(ok, limit, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < limit:
            if watch.poll() is not None:
                raise AssertionError("the watcher ended")
            if ok(doc()):
                print(f"ok   {what} after {time.monotonic() - t0:.1f} s: {doc().get('phase')} {doc().get('why', '')[:90]}", flush=True)
                return time.monotonic() - t0
            time.sleep(0.02)
        raise AssertionError(f"{what}: not within {limit} s: {doc().get('phase')} {doc().get('why')}")

    def order(topic, hz):
        fake.stdin.write(f"{topic} {hz}\n")
        fake.stdin.flush()

    fine = lambda x: x.get("phase") == "READY" and not x.get("why")  # noqa: E731
    try:
        until(fine, 20, "READY")
        time.sleep(3)
        c0, w0, t0 = usage(watch.pid)
        time.sleep(14)                             # past the 15 s after which rates count
        c1, w1, t1 = usage(watch.pid)
        assert fine(doc()), doc().get("why")
        wakes = (w1 - w0) / (t1 - t0)
        print(f"     {100 * (c1 - c0) / (t1 - t0):.1f} % of one core, the main thread wakes {wakes:.0f} times a second", flush=True)
        order(SILENT, 0)
        dt = until(lambda x: "silent" in str(x.get("why")), 6, "silent topic named")
        assert 2.8 <= dt <= 3.8, dt
        order(SILENT, 10)
        until(fine, 8, "silence cleared")
        time.sleep(9)
        assert fine(doc()), doc().get("why")
        order(SLOW, 3)
        until(lambda x: "slow" in str(x.get("why")), 14, "slow topic named")
        order(SLOW, 10)
        until(fine, 14, "slowness cleared")
        assert wakes <= WAKE_LIMIT, f"{wakes:.0f} wake-ups a second, at most {WAKE_LIMIT}"
        print("PASSED")
    finally:
        watch.terminate()
        fake.stdin.close()
        watch.wait(10)
        fake.wait(10)


if __name__ == "__main__":
    stack() if "--stack" in sys.argv else main()
