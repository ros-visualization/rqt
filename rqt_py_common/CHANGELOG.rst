^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rqt_py_common
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.1.0 (2026-12-23)
------------------
* Add rosdoc2 documentation for rqt_py_common (`#382 <https://github.com/ros-visualization/rqt/issues/382>`_)
  Add an overview and the rosdoc2 config, point the website, repository
  and bugtracker URLs to the right places, and fix docstrings that broke
  the API reference.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* rqt_py_common: generate the Constants IDL in the test instead of reading the build tree (`#383 <https://github.com/ros-visualization/rqt/issues/383>`_)
  test_get_message_constants_types_from_idl found the IDL through
  rqt_py_common_test_interfaces.__file_\_ and the colcon build-tree layout. Generate it
  from test/msg/Constants.msg with rosidl_adapter into a temporary share directory, so
  the test does not depend on how the test interfaces are built.
* Use the .msg names of the types in the message text (`#374 <https://github.com/ros-visualization/rqt/issues/374>`_)
  The Python classes give the IDL names, like double for float64. Add
  get_msg_type_name() and use it in the text of messages, services and
  actions, and in the types of the constants.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Fix Expand Selected in MessageTreeWidget (`#375 <https://github.com/ros-visualization/rqt/issues/375>`_)
  QModelIndex.child() doesn't exist in Qt 6, and it only expanded the
  first child of each level: go through all the children.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add get_message_constants_from_class to message_helpers (`#371 <https://github.com/ros-visualization/rqt/issues/371>`_)
* Contributors: Alejandro Hernández Cordero, Isaac, Michael Carroll

2.0.5 (2026-10-22)
------------------
* Added missing depencencies to package.xml (`#370 <https://github.com/ros-visualization/rqt/issues/370>`_)
* Contributors: Alejandro Hernández Cordero

2.0.4 (2026-09-14)
------------------
* Removed Qt5 (`#369 <https://github.com/ros-visualization/rqt/issues/369>`_)
* Contributors: Alejandro Hernández Cordero

2.0.3 (2026-09-04)
------------------

2.0.2 (2026-07-30)
------------------

2.0.1 (2026-06-18)
------------------
* Use logger.warning(), f-string , super() and Qt6 fixes (`#354 <https://github.com/ros-visualization/rqt/issues/354>`_)
* Removed deprecated static method get_full_grn (`#348 <https://github.com/ros-visualization/rqt/issues/348>`_)
* Removed dead code (`#349 <https://github.com/ros-visualization/rqt/issues/349>`_)
* Contributors: Alejandro Hernández Cordero

2.0.0 (2026-05-06)
------------------
* Cleanup headers (`#347 <https://github.com/ros-visualization/rqt/issues/347>`_)
* Contributors: Alejandro Hernández Cordero

1.10.4 (2026-04-24)
-------------------
* Use qt-base-dev / libqtwidgets (`#345 <https://github.com/ros-visualization/rqt/issues/345>`_)
* Contributors: Shane Loretz

1.10.3 (2026-04-13)
-------------------
* Support Qt6 (`#339 <https://github.com/ros-visualization/rqt/issues/339>`_)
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
* Stop using python_cmake_module. (`#304 <https://github.com/ros-visualization/rqt/issues/304>`_)
* Contributors: Chris Lalancette

1.7.3 (2024-10-03)
------------------
* Use an rclpy context manager. (`#312 <https://github.com/ros-visualization/rqt/issues/312>`_)
* Contributors: Chris Lalancette

1.7.2 (2024-07-23)
------------------

1.7.1 (2024-07-10)
------------------
* Added common test to rqt_py_common (`#310 <https://github.com/ros-visualization/rqt/issues/310>`_)
* Contributors: Alejandro Hernández Cordero

1.7.0 (2024-04-26)
------------------

1.6.0 (2024-03-28)
------------------
* Allow to autocomplete namespaced topics (`#299 <https://github.com/ros-visualization/rqt/issues/299>`_)
* Contributors: Alejandro Hernández Cordero

1.5.0 (2023-12-26)
------------------

1.4.1 (2023-06-07)
------------------

1.4.0 (2023-04-28)
------------------

1.3.2 (2023-04-11)
------------------
* Changes the use of __slots_\_ for the field and field type getter (`#289 <https://github.com/ros-visualization/rqt/issues/289>`_)
* Contributors: Eloy Briceno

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

1.1.1 (2021-04-12)
------------------

1.1.0 (2021-04-07)
------------------

1.0.7 (2021-02-05)
------------------
* Avoid installing test interfaces  (`#228 <https://github.com/ros-visualization/rqt/issues/228>`_)
* Contributors: Dirk Thomas

1.0.6 (2020-05-05)
------------------

1.0.5 (2019-09-30)
------------------
* use Python debug executable for Windows debug builds (`#196 <https://github.com/ros-visualization/rqt/issues/196>`_)

1.0.2 (2019-02-04)
------------------
* fixing srv and msg filters (`#188 <https://github.com/ros-visualization/rqt/issues/188>`_)
* Adding logic for actions (`#186 <https://github.com/ros-visualization/rqt/issues/186>`_)
  * Adding logic for actions
  * Modifications for latest rosidl_interface action changes
* Contributors: Mike Lautman, brawner

1.0.1 (2018-12-12)
------------------
* updating msg helpers to match the ament_index_python api (`#180 <https://github.com/ros-visualization/rqt/issues/180>`_)
* Contributors: Mike Lautman

1.0.0 (2018-12-11)
------------------
* use three dashed to separate request/reply, remove arbitrary alignment (`#176 <https://github.com/ros-visualization/rqt/issues/176>`_)
* remove undeclared dependency on std_srvs (`#175 <https://github.com/ros-visualization/rqt/issues/175>`_)
* add common message helpers (`#162 <https://github.com/ros-visualization/rqt/issues/162>`_)
* address feedback on the rqt_py_common port (`#155 <https://github.com/ros-visualization/rqt/issues/155>`_)
* remove pytests in favor of ament_lint_auto, moving rqt_gui resource to package specific destination (`#153 <https://github.com/ros-visualization/rqt/issues/153>`_)
* port rqt_py_common to ROS 2 (`#148 <https://github.com/ros-visualization/rqt/issues/148>`_)
* fixing missing import bugs (`#139 <https://github.com/ros-visualization/rqt/issues/139>`_)
* autopep8 (`#137 <https://github.com/ros-visualization/rqt/issues/137>`_)

0.5.0 (2017-04-24)
------------------
* migrated from `rqt_common_plugins` repo

0.4.7 (2017-03-02)
------------------

0.4.6 (2017-02-27)
------------------

0.4.5 (2017-02-03)
------------------

0.4.4 (2017-01-24)
------------------
* use Python 3 compatible syntax (`#421 <https://github.com/ros-visualization/rqt_common_plugins/pull/421>`_)
* add helper functions to find a slot inside a message by type

0.4.3 (2016-11-02)
------------------

0.4.2 (2016-09-19)
------------------

0.4.1 (2016-05-16)
------------------

0.4.0 (2016-04-27)
------------------
* Support Qt 5 (in Kinetic and higher) as well as Qt 4 (in Jade and earlier) (`#359 <https://github.com/ros-visualization/rqt_common_plugins/pull/359>`_)

0.3.13 (2016-03-08)
-------------------
* added unittest for MessageTreeModel
* fixed message_tree_model to list individual elements of simple-type array elements
* fixed topic_completer to handle array subscriptions
* Contributors: Robert Haschke

0.3.12 (2015-07-24)
-------------------

0.3.11 (2015-04-30)
-------------------

0.3.10 (2014-10-01)
-------------------

0.3.9 (2014-08-18)
------------------

0.3.8 (2014-07-15)
------------------

0.3.7 (2014-07-11)
------------------
* improve topic helpers to make more things plottable (`#246 <https://github.com/ros-visualization/rqt_common_plugins/issues/246>`_)
* export architecture_independent flag in package.xml (`#254 <https://github.com/ros-visualization/rqt_common_plugins/issues/254>`_)

0.3.6 (2014-06-02)
------------------

0.3.5 (2014-05-07)
------------------

0.3.4 (2014-01-28)
------------------

0.3.3 (2014-01-08)
------------------
* fix ui loading of plugin constainer widget

0.3.2 (2013-10-14)
------------------

0.3.1 (2013-10-09)
------------------

0.3.0 (2013-08-28)
------------------

0.2.17 (2013-07-04)
-------------------

0.2.16 (2013-04-09 13:33)
-------------------------

0.2.15 (2013-04-09 00:02)
-------------------------

0.2.14 (2013-03-14)
-------------------

0.2.13 (2013-03-11 22:14)
-------------------------

0.2.12 (2013-03-11 13:56)
-------------------------

0.2.11 (2013-03-08)
-------------------
* Add common system messaging pane widget

0.2.10 (2013-01-22)
-------------------

0.2.9 (2013-01-17)
------------------

0.2.8 (2013-01-11)
------------------

0.2.7 (2012-12-24)
------------------

0.2.6 (2012-12-23)
------------------

0.2.5 (2012-12-21 19:11)
------------------------

0.2.4 (2012-12-21 01:13)
------------------------

0.2.3 (2012-12-21 00:24)
------------------------

0.2.2 (2012-12-20 18:29)
------------------------

0.2.1 (2012-12-20 17:47)
------------------------

0.2.0 (2012-12-20 17:39)
------------------------
* first release of this package into groovy
