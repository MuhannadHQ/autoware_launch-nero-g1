#!/usr/bin/env python3
"""launch_restarter.py inside a real `ros2 launch`, with two small demo nodes (needs ROS 2; ~1 min, no Autoware):

    ROS_DOMAIN_ID=190 python3 scripts/test/live_launch_restarter.py

Not collected by pytest (it starts processes). Checks: a lost composable node is loaded again with its own parameters; a dead
process runs again with its own parameters; what must be refused is refused; a normal Stop ends the restarted ones.
"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.realpath(__file__))
SCRIPTS = os.path.dirname(HERE)
if os.environ.get("ROS_DOMAIN_ID", "0") in ("0", "42"):
    sys.exit("set ROS_DOMAIN_ID to a free test domain (190-199), never the car's")

LAUNCH_PY = f'''
import sys
sys.path.insert(0, {SCRIPTS!r})
from launch import LaunchDescription
from launch.actions import OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_restarter import setup
def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup),
                              IncludeLaunchDescription(AnyLaunchDescriptionSource("@XML@"))])
'''
XML = '''<launch>
  <group>
    <push-ros-namespace namespace="t"/>
    <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="">
      <composable_node pkg="demo_nodes_cpp" plugin="demo_nodes_cpp::ParameterBlackboard" name="board" namespace="">
        <param name="mark" value="from launch"/>
        <param name="number" value="7"/>
      </composable_node>
    </node_container>
    <node pkg="demo_nodes_cpp" exec="parameter_blackboard" name="alone">
      <param name="mark" value="own process"/>
    </node>
  </group>
</launch>
'''


def main():
    import rclpy
    from composition_interfaces.srv import ListNodes, UnloadNode
    from rcl_interfaces.srv import GetParameters
    from std_msgs.msg import String
    d = tempfile.mkdtemp(prefix="restarter_")
    open(d + "/t.launch.xml", "w").write(XML)
    open(d + "/t.launch.py", "w").write(LAUNCH_PY.replace("@XML@", d + "/t.launch.xml"))
    env = dict(os.environ, ROS_LOG_DIR=d + "/log")
    p = subprocess.Popen(["ros2", "launch", d + "/t.launch.py"], env=env, start_new_session=True,
                         stdout=open(d + "/out.txt", "w"), stderr=subprocess.STDOUT)
    rclpy.init()
    n = rclpy.create_node("restarter_test")
    answers = []
    n.create_subscription(String, "/nero/module_watch/restart_result", lambda m: answers.append(json.loads(m.data)), 10)
    pub = n.create_publisher(String, "/nero/module_watch/restart_cmd", 10)
    bad = []

    def check(name, ok, detail=""):
        print(("ok   " if ok else "FAIL ") + name, detail, flush=True)
        if not ok:
            bad.append(name)

    def spin(cond, limit):
        t = time.time()
        while time.time() - t < limit:
            rclpy.spin_once(n, timeout_sec=0.1)
            if cond():
                return True
        return False

    def call(tp, name, req, limit=10.0):
        c = n.create_client(tp, name)
        if not c.wait_for_service(timeout_sec=limit):
            return None
        f = c.call_async(req)
        spin(f.done, limit)
        return f.result() if f.done() else None

    def params(node, names):
        r = call(GetParameters, f"{node}/get_parameters", GetParameters.Request(names=names))
        return None if r is None else [v.string_value or v.integer_value for v in r.values]

    def restart(module, limit=30.0):
        answers.clear()
        t0 = time.time()
        pub.publish(String(data=json.dumps({"id": "x1", "module": module})))
        spin(lambda: any(a["state"] in ("ok", "failed") for a in answers), limit)
        a = answers[-1] if answers else {"state": "none", "msg": "no answer"}
        print(f"     {module}: {[x['state'] for x in answers]} {a['msg']!r} {time.time() - t0:.1f} s")
        return a

    def out():
        return open(d + "/out.txt").read()

    def pid_of(label_part):
        rows = [l for l in out().splitlines() if "process started with pid" in l and label_part in l]
        return int(rows[-1].rsplit("[", 1)[1].rstrip("]"))
    try:
        check("started", spin(lambda: "Loaded node '/t/board'" in out() and pub.get_subscription_count() > 0, 30))
        check("parameters", params("/t/board", ["mark", "number"]) == ["from launch", 7])
        check("refuses a loaded node", "still loaded" in restart("/t/board")["msg"])
        check("refuses a running process", "still running" in restart("parameter_blackboard-2")["msg"])
        check("refuses an unknown module", restart("/t/nothing")["state"] == "failed")
        nodes = call(ListNodes, "/t/box/_container/list_nodes", ListNodes.Request())
        uid = nodes.unique_ids[list(nodes.full_node_names).index("/t/board")]
        call(UnloadNode, "/t/box/_container/unload_node", UnloadNode.Request(unique_id=uid))
        check("loads a lost node again", restart("board")["state"] == "ok")
        check("with its own parameters", params("/t/board", ["mark", "number"]) == ["from launch", 7])
        check("and launch.log says so", out().count("Loaded node '/t/board' in container") == 2)
        os.kill(pid_of("parameter_blackboard-"), signal.SIGKILL)
        spin(lambda: "process has died" in out(), 10)
        check("starts a dead process again", restart("parameter_blackboard-2")["state"] == "ok")
        check("with its own parameters ", params("/t/alone", ["mark"]) == ["own process"])
        new = pid_of("parameter_blackboard-")
        check("the old label is gone", restart("parameter_blackboard-2")["state"] == "failed")
        os.kill(pid_of("component_container_mt-"), signal.SIGKILL)
        time.sleep(1.0)
        check("refuses a node of a dead container", "restart Autoware" in restart("/t/board")["msg"])
        check("refuses a dead container", "restart Autoware" in restart("component_container_mt-1")["msg"])
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(20)
        except subprocess.TimeoutExpired:
            pass
        check("a normal Stop ends everything", p.poll() is not None and not os.path.exists(f"/proc/{new}"))
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
        n.destroy_node()
        rclpy.shutdown()
    print("logs:", d)
    print("RESULT", "FAILED: " + ", ".join(bad) if bad else "all passed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
