Writing a Python plugin
=======================

``rqt_gui_py`` lets you write ``rqt`` plugins in Python with ``rclpy``.
This tutorial writes a plugin with a button that publishes a message, builds
it, and opens it in ``rqt``.

.. image:: images/hello_plugin.png
   :alt: The Hello plugin in rqt: a label with the number of messages sent and
         a Say hello button.

How a plugin is found
---------------------

.. image:: images/plugin_discovery.png
   :alt: The package exports plugin.xml for rqt_gui in package.xml; rqt reads
         it, imports the Python class and creates it with a context that
         holds the ROS node.

* The ``package.xml`` of the package exports a ``plugin.xml`` file for
  ``rqt_gui``.
* ``plugin.xml`` names the Python class, its base class
  ``rqt_gui_py::Plugin``, and where the plugin goes in the
  :menuselection:`Plugins` menu.
* ``rqt`` imports the class and creates it with a *context*.
  The context gives the plugin the ROS node (``context.node``), its
  arguments (``context.argv()``) and a place for its widgets
  (``context.add_widget()``).
* All the Python plugins of one ``rqt`` share one node, named
  ``rqt_gui_py_node_<process id>``.
  A plugin must not create its own node or call ``rclpy.init()``.

Writing the plugin
------------------

Open a terminal and source your ROS 2 installation.

1. Create the package:

   .. code-block:: console

      $ mkdir -p ~/rqt_ws/src
      $ cd ~/rqt_ws/src
      $ ros2 pkg create my_rqt_plugin --build-type ament_python --dependencies rclpy rqt_gui rqt_gui_py std_msgs python_qt_binding

2. Save the plugin as ``my_rqt_plugin/my_rqt_plugin/hello.py``:

   .. code-block:: python
      :caption: my_rqt_plugin/my_rqt_plugin/hello.py

      from python_qt_binding.QtWidgets import QLabel, QPushButton, QVBoxLayout, QWidget
      from rqt_gui_py.plugin import Plugin
      from std_msgs.msg import String


      class HelloPlugin(Plugin):

          def __init__(self, context):
              super().__init__(context)
              self.setObjectName('HelloPlugin')
              self._node = context.node
              self._publisher = self._node.create_publisher(String, 'hello', 10)
              self._count = 0

              # Arguments given with: rqt -s my_rqt_plugin --args ...
              self._name = ' '.join(context.argv()) or 'world'

              self._label = QLabel()
              button = QPushButton('Say hello')
              button.clicked.connect(self._say_hello)

              self._widget = QWidget()
              self._widget.setWindowTitle('Hello')
              # Several instances of a plugin get a number in their title.
              if context.serial_number() > 1:
                  self._widget.setWindowTitle('Hello (%d)' % context.serial_number())
              layout = QVBoxLayout(self._widget)
              layout.addWidget(self._label)
              layout.addWidget(button)
              context.add_widget(self._widget)
              self._update_label()

          def _say_hello(self):
              self._count += 1
              self._publisher.publish(String(data='Hello %s %d' % (self._name, self._count)))
              self._update_label()

          def _update_label(self):
              self._label.setText('Messages sent: %d' % self._count)

          def save_settings(self, plugin_settings, instance_settings):
              # Saved with the perspective when rqt is closed.
              instance_settings.set_value('count', self._count)

          def restore_settings(self, plugin_settings, instance_settings):
              self._count = int(instance_settings.value('count', 0))
              self._update_label()

          def shutdown_plugin(self):
              # Clean up before the plugin is closed.
              self._node.destroy_publisher(self._publisher)

3. Describe the plugin in ``my_rqt_plugin/plugin.xml``.
   ``type`` is the Python module and class, and the ``qtgui`` block places
   the plugin in the :menuselection:`Plugins --> Tutorials` menu.
   ``rqt`` adds the package name to ``name``, so the plugin is called
   ``my_rqt_plugin/Hello``:

   .. code-block:: xml
      :caption: my_rqt_plugin/plugin.xml

      <library path="my_rqt_plugin">
        <class name="Hello" type="my_rqt_plugin.hello.HelloPlugin"
               base_class_type="rqt_gui_py::Plugin">
          <description>A button that publishes a hello message.</description>
          <qtgui>
            <group>
              <label>Tutorials</label>
              <icon type="theme">folder</icon>
            </group>
            <label>Hello</label>
            <icon type="theme">face-smile</icon>
            <statustip>Publish a hello message.</statustip>
          </qtgui>
        </class>
      </library>

4. Export ``plugin.xml`` for ``rqt_gui``.
   In ``my_rqt_plugin/package.xml``, add this line inside ``<export>``:

   .. code-block:: xml

      <rqt_gui plugin="${prefix}/plugin.xml"/>

5. Install ``plugin.xml``.
   In ``my_rqt_plugin/setup.py``, add it to ``data_files``:

   .. code-block:: python

      data_files=[
          ('share/ament_index/resource_index/packages',
              ['resource/' + package_name]),
          ('share/' + package_name, ['package.xml', 'plugin.xml']),
      ],

6. Build the workspace and source it:

   .. code-block:: console

      $ cd ~/rqt_ws
      $ colcon build --packages-select my_rqt_plugin
      $ source install/setup.bash

Running the plugin
------------------

1. Start the plugin alone.
   ``rqt`` keeps a cache of the plugins it knows, so the first time use
   ``--force-discover`` to find the new one:

   .. code-block:: console

      $ rqt --force-discover -s my_rqt_plugin

2. In a second terminal, print the messages:

   .. code-block:: console

      $ ros2 topic echo /hello

3. Press *Say hello* twice.
   The label shows *Messages sent: 2* and the second terminal prints:

   .. code-block:: console

      data: Hello world 1
      ---
      data: Hello world 2
      ---

4. Close the window.
   The count is saved: start the plugin again and the label still shows
   *Messages sent: 2*.

   .. code-block:: console

      $ rqt -s my_rqt_plugin

5. Pass arguments to the plugin with ``--args``, which must be the last
   option.
   Close the window and start it again with a name:

   .. code-block:: console

      $ rqt -s my_rqt_plugin --args ROS

   Now *Say hello* publishes ``Hello ROS 3``.

6. The plugin is also in the menu of the full ``rqt`` window, in
   :menuselection:`Plugins --> Tutorials --> Hello`, and can be docked next to
   other plugins:

   .. code-block:: console

      $ rqt

7. Stop ``ros2 topic echo`` with ``Ctrl+C``.
