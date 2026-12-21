"""The conditions and values nero_module_watch adds to autoware.launch.xml, evaluated by launch's own parser (needs ROS
sourced, else skipped). A quoting slip there keeps all of Autoware from starting (live trial 12, 12-22 00:15)."""
import os
import xml.etree.ElementTree as ET

import pytest

launch = pytest.importorskip("launch")
from launch import LaunchContext  # noqa: E402
from launch.frontend.parse_substitution import parse_substitution  # noqa: E402
from launch.utilities import perform_substitutions  # noqa: E402
import launch_ros.substitutions  # noqa: E402,F401  (find-pkg-share)

XML = os.path.join(os.path.dirname(__file__), "..", "..", "launch", "autoware.launch.xml")


def value(text, monkeypatch, run_mode="online", **env):
    for k in ("NERO_MODULE_WATCH", "NERO_MODULE_WATCH_LIST"):
        monkeypatch.delenv(k, raising=False)
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    c = LaunchContext()
    c.launch_configurations["system_run_mode"] = run_mode
    c.environment.update(env)
    return perform_substitutions(c, parse_substitution(text)).lower()


def attr(tag, key, contains):
    for e in ET.parse(XML).getroot().iter(tag):
        if contains in (e.get("exec") or "") + (e.get("file") or ""):
            return e.get(key)
    raise AssertionError(f"{contains} is not in autoware.launch.xml")


def test_watcher_condition(monkeypatch):
    cond = attr("node", "if", "nero_module_watch.py")
    assert value(cond, monkeypatch) == "false"                                          # switch unset: as before
    assert value(cond, monkeypatch, NERO_MODULE_WATCH="0") == "false"
    assert value(cond, monkeypatch, NERO_MODULE_WATCH="1") == "true"
    assert value(cond, monkeypatch, "planning_simulation", NERO_MODULE_WATCH="1") == "false"
    assert value(cond, monkeypatch, "planning_simulation", NERO_MODULE_WATCH="1", NERO_MODULE_WATCH_LIST="/x.yaml") == "true"


def test_restarter_condition_and_order(monkeypatch):
    cond = attr("include", "if", "nero_module_restarter.launch.py")
    assert value(cond, monkeypatch) == "false" and value(cond, monkeypatch, NERO_MODULE_WATCH="1") == "true"
    first = next(e for e in ET.parse(XML).getroot() if e.tag in ("include", "group", "node"))
    assert "nero_module_restarter" in (first.get("file") or ""), "it must see every module's start"
