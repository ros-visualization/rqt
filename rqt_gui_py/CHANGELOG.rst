^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rqt_gui_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* Add a tutorial to write a Python rqt plugin (`#381 <https://github.com/ros-visualization/rqt/issues/381>`_)
  Add a step-by-step tutorial to write, install and run a Python plugin,
  verified by running it, with a diagram of the plugin discovery. Add the
  rosdoc2 config, point the website URL to docs.ros.org, remove the ROS 1
  mainpage and references, and fix a docstring.
  Claude-Session: https://claude.ai/code/session_01TwQfZpRn7cjY66P7jMGHwb
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix passing ROS args to plugins (both C++ and Python) (`#372 <https://github.com/ros-visualization/rqt/issues/372>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Martin Pecka

2.0.5 (2026-10-22)
------------------

2.0.4 (2026-09-14)
------------------

2.0.3 (2026-09-04)
------------------

2.0.2 (2026-07-30)
------------------

2.0.1 (2026-06-18)
------------------
* Use logger.warning(), f-string , super() and Qt6 fixes (`#354 <https://github.com/ros-visualization/rqt/issues/354>`_)
* Removed Python2 references and improve executor (`#353 <https://github.com/ros-visualization/rqt/issues/353>`_)
* Contributors: Alejandro Hernández Cordero

2.0.0 (2026-05-06)
------------------

1.10.4 (2026-04-24)
-------------------

1.10.3 (2026-04-13)
-------------------
* Support Qt6 (`#339 <https://github.com/ros-visualization/rqt/issues/339>`_)
* Contributors: Alejandro Hernández Cordero

1.10.2 (2025-10-17)
-------------------

1.10.1 (2025-10-09)
-------------------
* Fix setupTools deprecations (`#322 <https://github.com/ros-visualization/rqt/issues/322>`_)
* Contributors: mosfet80

1.10.0 (2025-04-28)
-------------------

1.9.0 (2025-02-02)
------------------
* Add in standard tests for rqt_gui and rqt_gui_py (`#318 <https://github.com/ros-visualization/rqt/issues/318>`_)
* Contributors: Chris Lalancette

1.8.0 (2024-11-20)
------------------

1.7.3 (2024-10-03)
------------------

1.7.2 (2024-07-23)
------------------

1.7.1 (2024-07-10)
------------------

1.7.0 (2024-04-26)
------------------

1.6.0 (2024-03-28)
------------------

1.5.0 (2023-12-26)
------------------

1.4.1 (2023-06-07)
------------------
* fix an exception raised while press ctrl+c to exit (`#291 <https://github.com/ros-visualization/rqt/issues/291>`_)
* Contributors: Chen Lihui

1.4.0 (2023-04-28)
------------------

1.3.2 (2023-04-11)
------------------

1.3.1 (2023-02-24)
------------------

1.3.0 (2023-02-14)
------------------
* [rolling] Update maintainers - 2022-11-07 (`#283 <https://github.com/ros-visualization/rqt/issues/283>`_)
* Contributors: Audrow Nash, Dharini Dutia, quarkytale

1.2.0 (2022-05-10)
------------------

1.1.3 (2022-04-05)
------------------

1.1.2 (2021-08-31)
------------------
* Use underscores instead of dashes in `setup.cfg` (`#254 <https://github.com/ros-visualization/rqt/issues/254>`_)
* Contributors: Abrar Rahman Protyasha

1.1.1 (2021-04-12)
------------------
* Fix a crash at shutdown (`#248 <https://github.com/ros-visualization/rqt/issues/248>`_)
* Contributors: Michael Jeronimo

1.1.0 (2021-04-07)
------------------

1.0.7 (2021-02-05)
------------------

1.0.6 (2020-05-05)
------------------

1.0.5 (2019-09-30)
------------------

1.0.2 (2019-02-04)
------------------

1.0.1 (2018-12-12)
------------------

1.0.0 (2018-12-11)
------------------
* fix install destination of plugin.xml (`#179 <https://github.com/ros-visualization/rqt/issues/179>`_)
* change to ament_python build type (`#169 <https://github.com/ros-visualization/rqt/issues/169>`_) (`#170 <https://github.com/ros-visualization/rqt/issues/170>`_)
* fix style to pass lint tests (`#172 <https://github.com/ros-visualization/rqt/issues/172>`_)
* fix ups (`#167 <https://github.com/ros-visualization/rqt/issues/167>`_, `#171 <https://github.com/ros-visualization/rqt/issues/171>`_)
* port rqt_gui_cpp to ROS 2 (`#163 <https://github.com/ros-visualization/rqt/issues/163>`_)
* spin executor in separate QThread (`#167 <https://github.com/ros-visualization/rqt/issues/167>`_)
* add subclass of plugin_context to pass around the rqt node (`#161 <https://github.com/ros-visualization/rqt/issues/161>`_)
* remove pytests in favor of ament_lint_auto, moving rqt_gui resource to package specific destination (`#153 <https://github.com/ros-visualization/rqt/issues/153>`_)
* add tests to rqt_gui_py (`#150 <https://github.com/ros-visualization/rqt/issues/150>`_)
* style changes (`#143 <https://github.com/ros-visualization/rqt/issues/143>`_)
* autopep8 (`#137 <https://github.com/ros-visualization/rqt/issues/137>`_)

0.5.0 (2017-04-24)
------------------
* version bump to match version of migrated package `rqt_py_common`

0.3.2 (2017-01-24)
------------------

0.3.1 (2016-04-01)
------------------

0.3.0 (2016-04-01)
------------------
* switch to Qt5 (`#106 <https://github.com/ros-visualization/rqt/pull/106>`_)

0.2.14 (2014-03-04)
-------------------

0.2.13 (2014-01-08)
-------------------

0.2.12 (2013-10-09)
-------------------

0.2.11 (2013-09-06)
-------------------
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
