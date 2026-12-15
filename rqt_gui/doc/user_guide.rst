Using rqt
=========

``rqt`` is a graphical tool for ROS 2 made of plugins: a node graph, a topic
monitor, a plot, a console, and many more.
``rqt_gui`` provides the main window, where several plugins can be docked
together, and their arrangement saved as a *perspective*.

.. image:: images/overview.png
   :alt: rqt with the Node Graph and Topic Monitor plugins docked side by side.

How it works
------------

.. image:: images/architecture.png
   :alt: rqt_gui finds the plugins exported for rqt_gui by installed packages
         and loads them through the Python or the C++ plugin provider, each
         with one ROS node shared by its plugins.

* Packages export their plugins for ``rqt_gui`` in their ``package.xml``.
  ``rqt`` finds them when it starts, and keeps a cache of them.
* Python plugins are loaded by ``rqt_gui_py`` and C++ plugins by
  ``rqt_gui_cpp``.
  Each provider creates one ROS node that all its plugins share:
  ``rqt_gui_py_node_<process id>`` and ``rqt_gui_cpp_node_<process id>``.
* To write a plugin, see the documentation of ``rqt_gui_py`` and
  ``rqt_gui_cpp``.

Starting it
-----------

.. code-block:: console

   $ rqt

``ros2 run rqt_gui rqt_gui`` does the same.
``rqt`` starts with the perspective used last time, or with an empty window
the first time.

Most plugins also have their own executable that opens only that plugin, for
example ``ros2 run rqt_graph rqt_graph``.
It is the same as ``rqt -s rqt_graph``.

The main window
---------------

The menu bar has:

:menuselection:`File`
   *Quit*.

:menuselection:`Plugins`
   The installed plugins, in groups such as *Introspection*, *Topics* or
   *Visualization*.
   Choose one to open it.
   A plugin can be opened several times; the second one gets *(2)* in its
   title, and so on.

:menuselection:`Running`
   The open plugins.
   Choose one to close it.

:menuselection:`Perspectives`
   The saved perspectives, and the commands to create, remove, import and
   export them.
   See `Perspectives`_.

:menuselection:`Help`
   *About*.

Each plugin has a title bar with these buttons:

.. image:: images/title_bar.png
   :alt: The title bar of a plugin with numbered buttons.

1. **Toggle dockable**: when off, the plugin can not be docked into another
   place of the window.
2. **Reload**: close and open the plugin again, for example after changing
   its code.
3. **Help**: open the website of the package of the plugin in a browser.
4. **Minimize**: move the plugin to a bar at the bottom of the window.
   Click its name in that bar to bring it back.
5. **Toggle floating**: take the plugin out of the main window as a separate
   window, or put it back.
6. **Close**: close the plugin.

Plugins that have options show one more button, with a gear, to open them.

To move a plugin, drag its title bar to another side of the window or on top
of another plugin, which makes tabs.

Perspectives
------------

A perspective is the set of open plugins, their position and size, and the
settings of each plugin.
``rqt`` saves the current perspective when it is closed, also with
``Ctrl+C`` in the terminal, and restores it the next time.

* :menuselection:`Perspectives --> Create perspective...` saves the current
  arrangement with a name.
  With *Clone current perspective* checked, the new perspective starts with
  the plugins that are open; otherwise it starts empty.
* Choose a perspective in the menu to switch to it.
* :menuselection:`Perspectives --> Remove perspective...` deletes one.
* :menuselection:`Perspectives --> Export...` and
  :menuselection:`Perspectives --> Import...` save a perspective to a
  ``.perspective`` file and load it back, for example to share it.

Start with a perspective with ``-p``, and list them with
``--list-perspectives``:

.. code-block:: console

   $ rqt --list-perspectives
   Default
   talker_listener
   $ rqt -p talker_listener

The perspectives and the settings are stored in
``~/.config/ros.org/rqt_gui.ini``.

Command line options
--------------------

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Option
     - Description
   * - ``-s PLUGIN``, ``--standalone PLUGIN``
     - Open only this plugin, without the menu bar.
       ``PLUGIN`` can be the package (``rqt_graph``), the plugin name
       (``rqt_graph/RosGraph``) or the name printed by ``--list-plugins``.
   * - ``--args ARGS...``
     - Arguments for the plugin opened with ``-s``.
       It must be the last option.
   * - ``-p NAME``, ``--perspective NAME``
     - Start with this perspective.
   * - ``--perspective-file FILE``
     - Start with a perspective exported to a file.
   * - ``-l``, ``--lock-perspective``
     - Hide the menu bar and the close buttons, so that the perspective can
       not be changed.
   * - ``-ht``, ``--hide-title``
     - Hide the title bars of the plugins.
       Together with ``-l`` it leaves only the plugins, for example for a
       dashboard.
   * - ``-f``, ``--freeze-layout``
     - Do not allow to move, dock or undock the plugins.
       Only together with ``-l``.
   * - ``-t``, ``--on-top``
     - Keep the window above the other windows.
   * - ``--clear-config``
     - Delete all the perspectives and settings, and start with an empty
       window.
   * - ``--force-discover``
     - Look for the installed plugins again instead of using the cache.
       Use it after installing a new plugin.
   * - ``--list-plugins``
     - Print the installed plugins and exit.
   * - ``--list-perspectives``
     - Print the saved perspectives and exit.
   * - ``--command-start-plugin PLUGIN``
     - Open a plugin in an ``rqt`` that is already running.
   * - ``-v``, ``--verbose``
     - Print debug messages.
