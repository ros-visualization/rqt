^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rqt_gui_cpp
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.1.0 (2026-12-23)
------------------
* Isolate the rqt settings file in the rqt_gui tests on Windows (`#387 <https://github.com/ros-visualization/rqt/issues/387>`_)
  The rqt_gui_py and rqt_gui_cpp tests point XDG_CONFIG_HOME at a
  temporary directory so that each run starts without saved settings.
  QSettings ignores XDG_CONFIG_HOME on Windows, so all runs there shared
  one settings file. The plugins loaded by
  _test_cb_runtime_plugins_get_ros_params were saved at exit and restored
  by the next run, which made the test fail with "loaded early by rqt_gui"
  when it was run more than once, as the repeated nightly jobs do.
  Explicitly redirect the QSettings path to the temporary directory.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Add a tutorial to write a C++ rqt plugin (`#380 <https://github.com/ros-visualization/rqt/issues/380>`_)
  Add a step-by-step tutorial to write, build and run a C++ plugin,
  verified by running it. Add the rosdoc2 config, point the website URL to
  docs.ros.org and remove the ROS 1 mainpage and references.
  Claude-Session: https://claude.ai/code/session_01TwQfZpRn7cjY66P7jMGHwb
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix passing ROS args to plugins (both C++ and Python) (`#372 <https://github.com/ros-visualization/rqt/issues/372>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Martin Pecka

2.0.5 (2026-10-22)
------------------

2.0.4 (2026-09-14)
------------------
* Removed Qt5 (`#369 <https://github.com/ros-visualization/rqt/issues/369>`_)
* Contributors: Alejandro Hernández Cordero

2.0.3 (2026-09-04)
------------------
* Removed Qt5 support (`#368 <https://github.com/ros-visualization/rqt/issues/368>`_)
* granular rclcpp includes (`#363 <https://github.com/ros-visualization/rqt/issues/363>`_)
* Contributors: Alejandro Hernández Cordero

2.0.2 (2026-07-30)
------------------
* Added unit test for Plufin base class (`#362 <https://github.com/ros-visualization/rqt/issues/362>`_)
* fix ROSspinThread shutdown data race and prune unloaded instances (`#361 <https://github.com/ros-visualization/rqt/issues/361>`_)
* drop redundant instance\_ member (`#360 <https://github.com/ros-visualization/rqt/issues/360>`_)
* Move implementation from hpp to cpp (`#359 <https://github.com/ros-visualization/rqt/issues/359>`_)
* modernize to cpp20 (`#358 <https://github.com/ros-visualization/rqt/issues/358>`_)
* Contributors: Alejandro Hernández Cordero

2.0.1 (2026-06-18)
------------------

2.0.0 (2026-05-06)
------------------
* Cleanup headers (`#347 <https://github.com/ros-visualization/rqt/issues/347>`_)
* Contributors: Alejandro Hernández Cordero

1.10.4 (2026-04-24)
-------------------
* Use qt-base-dev / libqtwidgets (`#345 <https://github.com/ros-visualization/rqt/issues/345>`_)
* fix: include unistd.h for getpid (`#341 <https://github.com/ros-visualization/rqt/issues/341>`_)
* Contributors: Daisuke Nishimatsu, Shane Loretz

1.10.3 (2026-04-13)
-------------------
* Support Qt6 (`#339 <https://github.com/ros-visualization/rqt/issues/339>`_)
* Removed deprecated header (`#340 <https://github.com/ros-visualization/rqt/issues/340>`_)
* Use qt6 as the default dependency from rosdep (`#337 <https://github.com/ros-visualization/rqt/issues/337>`_)
* Contributors: Alejandro Hernández Cordero

1.10.2 (2025-10-17)
-------------------

1.10.1 (2025-10-09)
-------------------
* fix compile with qt6 (`#321 <https://github.com/ros-visualization/rqt/issues/321>`_)
* Contributors: mosfet80

1.10.0 (2025-04-28)
-------------------

1.9.0 (2025-02-02)
------------------

1.8.0 (2024-11-20)
------------------

1.7.3 (2024-10-03)
------------------

1.7.2 (2024-07-23)
------------------
* Added common test to rqt_gui_cpp and deprecate h headers (`#311 <https://github.com/ros-visualization/rqt/issues/311>`_)
* Contributors: Alejandro Hernández Cordero

1.7.1 (2024-07-10)
------------------
* Updated deprecated qt_gui_cpp headers (`#309 <https://github.com/ros-visualization/rqt/issues/309>`_)
* Contributors: Alejandro Hernández Cordero

1.7.0 (2024-04-26)
------------------

1.6.0 (2024-03-28)
------------------

1.5.0 (2023-12-26)
------------------
* Switch to target_link_libraries. (`#297 <https://github.com/ros-visualization/rqt/issues/297>`_)
* Contributors: Chris Lalancette

1.4.1 (2023-06-07)
------------------

1.4.0 (2023-04-28)
------------------

1.3.2 (2023-04-11)
------------------

1.3.1 (2023-02-24)
------------------

1.3.0 (2023-02-14)
------------------
* Update rqt to C++17. (`#285 <https://github.com/ros-visualization/rqt/issues/285>`_)
* [rolling] Update maintainers - 2022-11-07 (`#283 <https://github.com/ros-visualization/rqt/issues/283>`_)
* Contributors: Audrow Nash, Chris Lalancette, Dharini Dutia, quarkytale

1.2.0 (2022-05-10)
------------------

1.1.3 (2022-04-05)
------------------
* Install includes to include\${PROJECT_NAME} (`#258 <https://github.com/ros-visualization/rqt/issues/258>`_)
* Contributors: Shane Loretz

1.1.2 (2021-08-31)
------------------
* Declare dependency to pluginlib (`#251 <https://github.com/ros-visualization/rqt/issues/251>`_)
* Contributors: Chris Lalancette

1.1.1 (2021-04-12)
------------------

1.1.0 (2021-04-07)
------------------
* use tgt compile features (`#247 <https://github.com/ros-visualization/rqt/issues/247>`_)
* Contributors: Audrow Nash

1.0.7 (2021-02-05)
------------------

1.0.6 (2020-05-05)
------------------
* avoid new deprecations (`#225 <https://github.com/ros-visualization/rqt/issues/225>`_)
* replace deprecated usage of rclcpp::is_initialized() (`#215 <https://github.com/ros-visualization/rqt/issues/215>`_)
* Contributors: Jacob Perron, William Woodall

1.0.5 (2019-09-30)
------------------
* drop unnecessary MOC compilation (`#203 <https://github.com/ros-visualization/rqt/issues/203>`_)

1.0.2 (2019-02-04)
------------------

1.0.1 (2018-12-12)
------------------

1.0.0 (2018-12-11)
------------------
* skip rqt_gui_cpp on Windows (`#177 <https://github.com/ros-visualization/rqt/issues/177>`_)
* use non-deprecated header (`#173 <https://github.com/ros-visualization/rqt/issues/173>`_)
* port rqt_gui_cpp to ROS 2 (`#163 <https://github.com/ros-visualization/rqt/issues/163>`_)
* address feedback on the rqt_py_common port (`#155 <https://github.com/ros-visualization/rqt/issues/155>`_)
* ignore unported packages (`#157 <https://github.com/ros-visualization/rqt/issues/157>`_)
* style changes (`#143 <https://github.com/ros-visualization/rqt/issues/143>`_)

0.5.0 (2017-04-24)
------------------
* version bump to match version of migrated package `rqt_py_common`

0.3.2 (2017-01-24)
------------------

0.3.1 (2016-04-01)
------------------
* add missing build dependency

0.3.0 (2016-04-01)
------------------
* switch to Qt5 (`#106 <https://github.com/ros-visualization/rqt/pull/106>`_)

0.2.14 (2014-03-04)
-------------------
* add ros spinner thread for cpp plugins (`#95 <https://github.com/ros-visualization/rqt/issues/95>`_)

0.2.13 (2014-01-08)
-------------------

0.2.12 (2013-10-09)
-------------------

0.2.11 (2013-09-06)
-------------------
* fix wait for master for cpp plugins (`ros-visualization/rqt_common_plugins#173 <https://github.com/ros-visualization/rqt_common_plugins/issues/173>`_)
* detect master with background thread (`ros-visualization/rqt_common_plugins#169 <https://github.com/ros-visualization/rqt_common_plugins/issues/169>`_)

0.2.10 (2013-08-21)
-------------------
* check for master before loading a plugin and ask the user if not found (`#67 <https://github.com/ros-visualization/rqt/issues/67>`_)

0.2.9 (2013-06-06)
------------------

0.2.8 (2013-01-11)
------------------

0.2.7 (2012-12-31)
------------------
* first public release for Groovy
