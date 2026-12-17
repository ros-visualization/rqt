The rqt packages
================

``rqt`` is a graphical tool for ROS 2 made of plugins.
This package installs nothing by itself: it depends on the packages that make
up the framework.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Package
     - Use it to
   * - `rqt_gui <https://docs.ros.org/en/rolling/p/rqt_gui/>`_
     - Start ``rqt``, dock plugins together and save perspectives.
       Start here to use ``rqt``.
   * - `rqt_gui_py <https://docs.ros.org/en/rolling/p/rqt_gui_py/>`_
     - Write a plugin in Python with ``rclpy``.
   * - `rqt_gui_cpp <https://docs.ros.org/en/rolling/p/rqt_gui_cpp/>`_
     - Write a plugin in C++ with ``rclcpp``.
   * - `rqt_py_common <https://docs.ros.org/en/rolling/p/rqt_py_common/>`_
     - Reuse widgets and helpers shared by the Python plugins, such as a
       message tree or a topic completer.

The plugins themselves (``rqt_graph``, ``rqt_plot``, ``rqt_console``,
``rqt_image_view``, ...) are in other packages.
Install them all with the ``rqt_common_plugins`` package.

.. code-block:: console

   $ rqt
