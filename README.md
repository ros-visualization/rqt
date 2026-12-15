# rqt

`rqt` is a graphical tool for ROS 2 made of plugins: a node graph, a topic monitor, a plot, a console, and many more.
Several plugins can be docked in one window and their arrangement saved as a perspective.

![rqt with two plugins](https://raw.githubusercontent.com/ros-visualization/rqt/rolling/rqt_gui/doc/images/overview.png)

This repository contains the framework:

| Package | Documentation |
|---|---|
| `rqt` | [Overview of the packages](https://docs.ros.org/en/rolling/p/rqt/) |
| `rqt_gui` | [Using rqt](https://docs.ros.org/en/rolling/p/rqt_gui/): main window, perspectives, command line |
| `rqt_gui_py` | [Writing a Python plugin](https://docs.ros.org/en/rolling/p/rqt_gui_py/) |
| `rqt_gui_cpp` | [Writing a C++ plugin](https://docs.ros.org/en/rolling/p/rqt_gui_cpp/) |
| `rqt_py_common` | [Helpers for Python plugins](https://docs.ros.org/en/rolling/p/rqt_py_common/) |

The plugins are in other repositories, and the `rqt_common_plugins` package installs the usual ones.
