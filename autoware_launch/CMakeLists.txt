cmake_minimum_required(VERSION 3.5)
project(autoware_launch)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# [nero 2026-12-21 launchcheck] nero_module_watch (NERO_MODULE_WATCH=1 in autoware.launch.xml) and its pure-Python parts
install(PROGRAMS scripts/nero_module_watch.py scripts/check_expected.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/launchlog.py scripts/modcheck.py scripts/watch_core.py scripts/launch_restarter.py DESTINATION lib/${PROJECT_NAME})

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
  rviz
)
