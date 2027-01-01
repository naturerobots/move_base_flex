^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mbf_simple_nav
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.3.2 (2027-01-01)
------------------
* SimplePluginFactorySet: pass the shared transform buffer to planners and plan refiners

1.3.1 (2026-12-29)
------------------
* Fix deadlock in the integration test: stop the executor before destructing the nodes
* Run tests isolated, each in its own ROS domain

1.3.0 (2026-12-29)
------------------
* Add SimplePluginFactorySet, which creates and initializes the mbf_simple_core plugins, see #409
* SimpleNavigationServer: add constructor parameter plugin_factory_set, see #409
* API break: SimpleNavigationServer is final. To implement your own server, derive from AbstractNavigationServer and pass it a SimplePluginFactorySet
* Rename headers from .h to .hpp. The old .h headers still work, but are obsolete and will be removed in 2.0.0
* Action servers are no longer advertised in the constructor, but at the end of ``initializeServerComponents()``, once all plugins are loaded (#397)
* Fix ``move_base`` not using the loaded recovery behaviors when the goal specifies none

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

1.0.4 (2026-03-05)
------------------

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

0.4.0 (2021-10-26)
------------------

0.3.4 (2020-12-02)
------------------

0.3.3 (2020-11-05)
------------------

0.3.2 (2020-05-25)
------------------

0.3.1 (2020-04-07)
------------------

0.3.0 (2020-03-31)
------------------
* unify license declaration to BSD-3

0.2.5 (2019-10-11)
------------------

0.2.4 (2019-06-16)
------------------

0.2.3 (2018-11-14)
------------------

0.2.2 (2018-10-10)
------------------

0.2.1 (2018-10-03)
------------------
* Make MBF melodic and indigo compatible
* Fix GoalHandle references bug in callbacks

0.2.0 (2018-09-11)
------------------
* Update copyright and 3-clause-BSD license
* Concurrency for planners, controllers and recovery behaviors

0.1.0 (2018-03-22)
------------------
* First release of move_base_flex for kinetic and lunar
