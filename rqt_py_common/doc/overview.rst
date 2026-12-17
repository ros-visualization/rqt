Overview
========

``rqt_py_common`` has widgets and helpers shared by ``rqt`` plugins written in
Python.
It provides no plugin itself.

Message and topic helpers
   ``message_helpers`` and ``topic_helpers`` get message, service and action
   classes from their type names and look into their fields.
   ``topic_dict``, ``rqt_ros_graph`` and ``rqt_roscomm_util`` give
   information about the ROS graph.

Widgets and models
   ``MessageTreeWidget`` and ``MessageTreeModel`` show a message as a tree,
   ``TopicTreeModel`` adds the topics, ``TopicCompleter`` completes topic
   names in a text field, ``ExtendedComboBox`` filters its items while
   typing, and ``PluginContainerWidget`` frames the widget of a plugin with a
   status bar.

Settings
   ``ini_helper`` packs and unpacks values to save them in the plugin
   settings.

See the API reference for the details.
