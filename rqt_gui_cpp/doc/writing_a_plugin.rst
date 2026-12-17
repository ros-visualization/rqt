Writing a C++ plugin
====================

``rqt_gui_cpp`` lets you write ``rqt`` plugins in C++ with ``rclcpp``.
This tutorial writes a plugin with a button that publishes a message, builds
it, and opens it in ``rqt``.

.. image:: images/hello_cpp_plugin.png
   :alt: The Hello C++ plugin in rqt: a label with the number of messages
         sent and a Say hello button.

How a plugin is loaded
----------------------

* The plugin is a class that inherits from ``rqt_gui_cpp::Plugin``, built
  into a shared library and exported with ``pluginlib``.
* The ``package.xml`` of the package exports a ``plugin.xml`` file for
  ``rqt_gui``, which names the class and where it goes in the
  :menuselection:`Plugins` menu.
* ``rqt`` loads the library, creates the plugin, gives it the ROS node in
  ``node_`` and then calls ``initPlugin()`` with a context, where the plugin
  adds its widgets.
* All the C++ plugins of one ``rqt`` share one node, named
  ``rqt_gui_cpp_node_<process id>``.
  A plugin must not create its own node or call ``rclcpp::init()``.

Writing the plugin
------------------

Open a terminal and source your ROS 2 installation.

1. Create the package:

   .. code-block:: console

      $ mkdir -p ~/rqt_ws/src
      $ cd ~/rqt_ws/src
      $ ros2 pkg create my_rqt_cpp_plugin --build-type ament_cmake --dependencies rclcpp rqt_gui_cpp qt_gui_cpp pluginlib std_msgs

2. Save the class declaration as
   ``my_rqt_cpp_plugin/include/my_rqt_cpp_plugin/hello_plugin.hpp``.
   The class needs ``Q_OBJECT`` to use Qt signals and slots:

   .. code-block:: cpp
      :caption: my_rqt_cpp_plugin/include/my_rqt_cpp_plugin/hello_plugin.hpp

      #ifndef MY_RQT_CPP_PLUGIN__HELLO_PLUGIN_HPP_
      #define MY_RQT_CPP_PLUGIN__HELLO_PLUGIN_HPP_

      #include <QLabel>
      #include <QWidget>

      #include "qt_gui_cpp/plugin_context.hpp"
      #include "qt_gui_cpp/settings.hpp"
      #include "rclcpp/rclcpp.hpp"
      #include "rqt_gui_cpp/plugin.hpp"
      #include "std_msgs/msg/string.hpp"

      namespace my_rqt_cpp_plugin
      {

      class HelloPlugin : public rqt_gui_cpp::Plugin
      {
        Q_OBJECT

      public:
        HelloPlugin();

        void initPlugin(qt_gui_cpp::PluginContext & context) override;
        void shutdownPlugin() override;
        void saveSettings(
          qt_gui_cpp::Settings & plugin_settings,
          qt_gui_cpp::Settings & instance_settings) const override;
        void restoreSettings(
          const qt_gui_cpp::Settings & plugin_settings,
          const qt_gui_cpp::Settings & instance_settings) override;

      private slots:
        void sayHello();

      private:
        void updateLabel();

        QWidget * widget_ = nullptr;
        QLabel * label_ = nullptr;
        int count_ = 0;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
      };

      }  // namespace my_rqt_cpp_plugin

      #endif  // MY_RQT_CPP_PLUGIN__HELLO_PLUGIN_HPP_

3. Save the implementation as
   ``my_rqt_cpp_plugin/src/hello_plugin.cpp``.
   ``PLUGINLIB_EXPORT_CLASS`` exports the class for ``pluginlib``:

   .. code-block:: cpp
      :caption: my_rqt_cpp_plugin/src/hello_plugin.cpp

      #include "my_rqt_cpp_plugin/hello_plugin.hpp"

      #include <QPushButton>
      #include <QVBoxLayout>

      #include "pluginlib/class_list_macros.hpp"

      namespace my_rqt_cpp_plugin
      {

      HelloPlugin::HelloPlugin()
      {
        setObjectName("HelloPlugin");
      }

      void HelloPlugin::initPlugin(qt_gui_cpp::PluginContext & context)
      {
        // node_ is the ROS node of rqt, set before initPlugin() is called.
        publisher_ = node_->create_publisher<std_msgs::msg::String>("hello", 10);

        widget_ = new QWidget();
        widget_->setWindowTitle("Hello C++");
        if (context.serialNumber() > 1) {
          widget_->setWindowTitle(
            widget_->windowTitle() + " (" + QString::number(context.serialNumber()) + ")");
        }
        label_ = new QLabel();
        auto button = new QPushButton("Say hello");
        connect(button, &QPushButton::clicked, this, &HelloPlugin::sayHello);
        auto layout = new QVBoxLayout(widget_);
        layout->addWidget(label_);
        layout->addWidget(button);
        context.addWidget(widget_);
        updateLabel();
      }

      void HelloPlugin::sayHello()
      {
        ++count_;
        std_msgs::msg::String msg;
        msg.data = "Hello from C++ " + std::to_string(count_);
        publisher_->publish(msg);
        updateLabel();
      }

      void HelloPlugin::updateLabel()
      {
        label_->setText(QString("Messages sent: %1").arg(count_));
      }

      void HelloPlugin::shutdownPlugin()
      {
        publisher_.reset();
      }

      void HelloPlugin::saveSettings(
        qt_gui_cpp::Settings & /*plugin_settings*/,
        qt_gui_cpp::Settings & instance_settings) const
      {
        instance_settings.setValue("count", count_);
      }

      void HelloPlugin::restoreSettings(
        const qt_gui_cpp::Settings & /*plugin_settings*/,
        const qt_gui_cpp::Settings & instance_settings)
      {
        count_ = instance_settings.value("count", 0).toInt();
        updateLabel();
      }

      }  // namespace my_rqt_cpp_plugin

      PLUGINLIB_EXPORT_CLASS(my_rqt_cpp_plugin::HelloPlugin, rqt_gui_cpp::Plugin)

4. Describe the plugin in ``my_rqt_cpp_plugin/plugin.xml``.
   ``path`` is the name of the library, and the base class is
   ``rqt_gui_cpp::Plugin``:

   .. code-block:: xml
      :caption: my_rqt_cpp_plugin/plugin.xml

      <library path="my_rqt_cpp_plugin">
        <class name="my_rqt_cpp_plugin/HelloCpp" type="my_rqt_cpp_plugin::HelloPlugin"
               base_class_type="rqt_gui_cpp::Plugin">
          <description>A button that publishes a hello message.</description>
          <qtgui>
            <group>
              <label>Tutorials</label>
              <icon type="theme">folder</icon>
            </group>
            <label>Hello C++</label>
            <icon type="theme">face-smile</icon>
            <statustip>Publish a hello message.</statustip>
          </qtgui>
        </class>
      </library>

5. In ``my_rqt_cpp_plugin/CMakeLists.txt``, add these lines before
   ``ament_package()``.
   ``CMAKE_AUTOMOC`` runs the Qt meta-object compiler on the header, and
   ``pluginlib_export_plugin_description_file`` exports ``plugin.xml`` for
   ``rqt_gui``:

   .. code-block:: cmake
      :caption: my_rqt_cpp_plugin/CMakeLists.txt (part 1)

      find_package(Qt6 REQUIRED COMPONENTS Widgets)
      set(CMAKE_AUTOMOC ON)

      add_library(${PROJECT_NAME} SHARED
        src/hello_plugin.cpp
        include/my_rqt_cpp_plugin/hello_plugin.hpp)
      target_include_directories(${PROJECT_NAME} PUBLIC include)
      target_link_libraries(${PROJECT_NAME}
        pluginlib::pluginlib
        qt_gui_cpp::qt_gui_cpp
        rclcpp::rclcpp
        rqt_gui_cpp::rqt_gui_cpp
        ${std_msgs_TARGETS}
        Qt6::Widgets)

      install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

      pluginlib_export_plugin_description_file(rqt_gui plugin.xml)

6. Export ``plugin.xml`` for ``rqt_gui``.
   In ``my_rqt_cpp_plugin/package.xml``, add this line inside ``<export>``:

   .. code-block:: xml

      <rqt_gui plugin="${prefix}/plugin.xml"/>

7. Build the workspace and source it:

   .. code-block:: console

      $ cd ~/rqt_ws
      $ colcon build --packages-select my_rqt_cpp_plugin
      $ source install/setup.bash

Running the plugin
------------------

1. Start the plugin alone.
   The first time, use ``--force-discover`` so that ``rqt`` finds it:

   .. code-block:: console

      $ rqt --force-discover -s my_rqt_cpp_plugin

2. In a second terminal, print the messages:

   .. code-block:: console

      $ ros2 topic echo /hello

3. Press *Say hello* twice.
   The label shows *Messages sent: 2* and the second terminal prints:

   .. code-block:: console

      data: Hello from C++ 1
      ---
      data: Hello from C++ 2
      ---

4. Close the window and start the plugin again: the count is restored.

   .. code-block:: console

      $ rqt -s my_rqt_cpp_plugin

5. The plugin is also in the full ``rqt`` window, in
   :menuselection:`Plugins --> Tutorials --> Hello C++`.

6. Stop ``ros2 topic echo`` with ``Ctrl+C``.
