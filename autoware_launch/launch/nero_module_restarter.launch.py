"""[nero 2026-12-21 launchcheck] NERO_MODULE_WATCH=1: the launch process keeps how it started every module, so the
dashboard's Restart button can restart one module alone. Must be included before anything else (autoware.launch.xml).
See scripts/launch_restarter.py. It starts and changes nothing by itself, and Autoware starts without it if it is broken."""
import os
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction


def generate_launch_description():
    try:
        sys.path.insert(0, os.path.join(get_package_prefix("autoware_launch"), "lib", "autoware_launch"))
        try:
            from launch_restarter import setup
        finally:
            sys.path.pop(0)
        return LaunchDescription([OpaqueFunction(function=setup)])
    except Exception as exc:  # noqa: BLE001
        return LaunchDescription([LogInfo(msg=f"nero_module_restarter not available: {type(exc).__name__}: {exc}")])
