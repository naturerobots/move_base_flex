^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rviz_mbf_plugins
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.3.2 (2027-01-01)
------------------
* Add plan refiners to the goal actions panel: a chain of refiners can be applied between planner and controller
* Move the server and plugin selection of the goal actions panel into the respective boxes
* Add option to the goal actions panel to only plan and refine, without executing the path
* Fix crash if the list of planners or controllers is not set or has the wrong type

1.3.1 (2026-12-29)
------------------
* No changes

1.3.0 (2026-12-29)
------------------
* Export dependencies, so that downstream packages can link against the plugins, see #408
* Smooth transition between exe_path goals, see #404
* Do not block the Qt main thread while reconnecting, see #401

1.2.1 (2026-07-23)
------------------
* Remove ament_cmake_ros dependency

1.2.0 (2026-07-09)
------------------
* ROS 2 Lyrical Compatibility
* Non-blocking RobotInfo for faster control cycles

1.1.0 (2026-06-18)
------------------
* Added PlanRefiner interface, see #353

1.0.5 (2026-03-06)
------------------
* fixed missing dependency, see #378

1.0.4 (2026-03-05)
------------------
* added missing dependencies to rviz_mbf_plugins, see #376

1.0.3 (2026-03-05)
------------------

1.0.2 (2026-02-10)
------------------
* Removed unused dependencies, see #368

1.0.1 (2026-02-10)
------------------
* Fixes tests, see #362

1.0.0 (2025-06-03)
------------------
* ROS 2 migration, see #346