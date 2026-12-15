Tutorials
=========

The tutorials use the ``talker`` and ``listener`` demo nodes.
Source your ROS 2 installation in each new terminal.

.. contents::
   :local:

Docking plugins and saving a perspective
----------------------------------------

1. In the first terminal, start the talker:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp talker

2. In a second terminal, start the listener:

   .. code-block:: console

      $ ros2 run demo_nodes_cpp listener

3. In a third terminal, start ``rqt`` with an empty configuration:

   .. code-block:: console

      $ rqt --clear-config

   The window is empty and explains how to add plugins.

4. Choose :menuselection:`Plugins --> Introspection --> Node Graph`, and
   press its refresh button (the first button of its toolbar).
   It shows ``/talker`` publishing ``/chatter`` to ``/listener``.

5. Choose :menuselection:`Plugins --> Topics --> Topic Monitor`.
   It is docked next to the node graph:

   .. image:: images/overview.png
      :alt: rqt with the Node Graph and Topic Monitor plugins docked side by
            side.

6. Open the :menuselection:`Running` menu: it lists the two plugins, and
   choosing one closes it.

7. Save this arrangement: choose
   :menuselection:`Perspectives --> Create perspective...`, type
   ``talker_listener`` and press *OK*.
   Keep *Clone current perspective* checked so that the new perspective has
   the two plugins.

   .. image:: images/create_perspective.png
      :alt: The Create perspective dialog with the name talker_listener.

   The window title is now *talker_listener - rqt*.

8. Close ``rqt`` with :menuselection:`File --> Quit`.

9. List the perspectives and start ``rqt`` with the new one:

   .. code-block:: console

      $ rqt --list-perspectives
      Default
      talker_listener
      $ rqt -p talker_listener

   The two plugins are back in the same place.

10. Close ``rqt``.

Making a dashboard
------------------

A locked perspective without title bars works as a dashboard.
This tutorial uses the perspective of the first tutorial, with the talker and
the listener still running.

1. Start ``rqt`` locked to the perspective, without title bars:

   .. code-block:: console

      $ rqt -p talker_listener -l -ht

   There is no menu bar and no title bar, only the plugins:

   .. image:: images/dashboard.png
      :alt: rqt with the two plugins and no menu bar or title bars.

2. Close the window with ``Ctrl+C`` in the terminal.

Opening a single plugin
-----------------------

1. Open the node graph alone, with the talker and the listener still running:

   .. code-block:: console

      $ rqt -s rqt_graph

   The window has only the node graph, without the menu bar.
   ``ros2 run rqt_graph rqt_graph`` does the same.

2. Close it, and print the names of the installed plugins:

   .. code-block:: console

      $ rqt --list-plugins
      rqt_action.action_plugin.ActionPlugin
      rqt_bag.bag.Bag
      rqt_console.console.Console
      rqt_graph.ros_graph.RosGraph
      ...

   Any of these names works with ``-s``, as well as the package name.

3. Stop the talker and the listener with ``Ctrl+C``.
