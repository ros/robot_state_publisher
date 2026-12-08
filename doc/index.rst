robot_state_publisher
=====================

``robot_state_publisher`` publishes the pose of each link of a robot on tf2.
It reads the description of the robot, a `URDF <https://docs.ros.org/en/rolling/p/urdf/>`_,
and the positions of its joints, from ``/joint_states``.
Other nodes, like RViz, then know where each part of the robot is.

.. code-block:: console

   $ sudo apt install ros-rolling-robot-state-publisher

.. image:: images/rviz_arm.png
   :alt: The arm of the tutorial in RViz, with the frames of its links
   :width: 600

Follow :doc:`tutorials` to publish the state of a small arm step by step.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   C++ API </generated/index>
   Package information </standards>

1. How it works
---------------

.. image:: images/how_it_works.svg
   :alt: robot_state_publisher reads robot_description and /joint_states, and publishes /tf_static, /tf and /robot_description.

At startup, ``robot_state_publisher`` reads the URDF and builds the tree of the links of the robot: each joint is a transform from its parent link to its child link.

* Fixed joints never move: their transforms are published once, on ``/tf_static``.
  ``/tf_static`` keeps them (transient local QoS), so nodes that start later get them too.
* Moving joints (``revolute``, ``continuous``, ``prismatic``) depend on the position of the joint.
  Their transforms are published on ``/tf`` each time a ``sensor_msgs/msg/JointState`` arrives on ``/joint_states``,
  with the stamp of the message.

The tree of the arm of the tutorial:

.. image:: images/tf_tree.svg
   :alt: The links of the arm, connected by fixed, moving and mimic joints.

Things to know:

* ``robot_state_publisher`` doesn't move the robot, nor make up joint positions.
  A moving joint that is not in ``/joint_states`` is not published, and the links after it are not connected to the tree.
  The joint positions come from the drivers of the robot, from a simulator, or from
  ``joint_state_publisher`` and ``joint_state_publisher_gui``, which publish fixed positions, or positions set with sliders.
* A ``mimic`` joint follows another joint: its position is ``multiplier * position + offset``.
  It doesn't need to be in ``/joint_states``.
* ``floating`` joints are not published: another node, like a localization node, must publish them.
* ``JointState`` messages need a stamp (``header.stamp``): see :ref:`Known issues`.

2. Topics
---------

Subscribed:

* ``joint_states`` (``sensor_msgs/msg/JointState``): the positions of the joints.
  Subscribed with the sensor data QoS (best effort), which receives reliable publishers too.
  Its QoS can be changed with the ``qos_overrides./joint_states.subscription.*`` parameters.
* ``robot_description`` (``std_msgs/msg/String``): the URDF, only if ``use_robot_description_topic`` is true.

Published:

* ``/tf`` (``tf2_msgs/msg/TFMessage``): the transforms of the moving joints.
* ``/tf_static`` (``tf2_msgs/msg/TFMessage``): the transforms of the fixed joints.
* ``robot_description`` (``std_msgs/msg/String``): the URDF, with the transient local QoS, only if ``use_robot_description_topic`` is false.
  RViz and other tools read the robot from it.

``/tf`` and ``/tf_static`` are absolute: they don't change with the namespace of the node.
``joint_states`` and ``robot_description`` are relative: in the namespace ``/robot1``, they are ``/robot1/joint_states`` and ``/robot1/robot_description``.

3. Parameters
-------------

* ``robot_description`` (string): the URDF, as text.
  Required, unless ``use_robot_description_topic`` is true.
  It can be changed while the node runs: the new URDF is checked, and refused if it can't be parsed.
* ``use_robot_description_topic`` (bool, default false): read the URDF from the ``robot_description`` topic instead of the parameter.
  The node then waits for a URDF on the topic, and uses each new one.
  It is only read at startup.
* ``publish_frequency`` (double, default 20.0): the maximum frequency, in Hz, of the transforms of each joint on ``/tf``.
  ``JointState`` messages that come faster are skipped: a joint is published again only when the stamp of the message is
  at least ``1 / publish_frequency`` seconds after the last one that was published.
  It doesn't republish anything on its own: without ``JointState`` messages, nothing is published on ``/tf``.
  It must be in ``(0, 1000]``.
* ``ignore_timestamp`` (bool, default false): publish all the ``JointState`` messages, without ``publish_frequency``.
* ``frame_prefix`` (string, default ``""``): a prefix for the names of all the frames, like ``robot1/``.
  With it, several robots with the same URDF can publish on the same ``/tf``.

``publish_frequency``, ``ignore_timestamp`` and ``frame_prefix`` can be changed while the node runs, but see :ref:`Known issues`.

4. Giving the URDF
------------------

From a launch file, read the file into the parameter:

.. code-block:: python

   import os

   from launch import LaunchDescription
   from launch_ros.actions import Node


   def generate_launch_description():
       urdf_file = os.path.join(os.path.dirname(__file__), 'arm.urdf')
       with open(urdf_file, 'r') as f:
           robot_description = f.read()

       return LaunchDescription([
           Node(
               package='robot_state_publisher',
               executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description}],
           ),
       ])

With `xacro <https://github.com/ros/xacro>`_, run it with ``Command``, and keep the result as a string with ``ParameterValue``:

.. code-block:: python

   from launch.substitutions import Command
   from launch_ros.parameter_descriptions import ParameterValue

   robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

From the command line:

.. code-block:: console

   $ ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat arm.urdf)"

On the command line, the value is read as YAML: a ``:`` followed by a space, like in the comment ``<!-- Note: ... -->``,
makes it fail with ``Couldn't parse parameter override rule``. Launch files don't have this problem.

The ``launch`` directory of this package has more examples, in Python and XML.

``robot_state_publisher`` is also a component, ``robot_state_publisher::RobotStatePublisher``, that can be loaded in a component container.

.. _Known issues:

5. Known issues
---------------

* ``JointState`` messages without a stamp (``header.stamp`` is 0) are ignored, without a warning: nothing is published on ``/tf``.
  ``ros2 topic pub`` needs ``header: {stamp: now}``.
  With ``ignore_timestamp``, they are published with the stamp 0: tf2 can only use them for the latest transform, not at a given time.
* Changing ``frame_prefix`` while the node runs only changes ``/tf``: ``/tf_static`` keeps the old prefix, until the URDF changes.
* With ``use_robot_description_topic``, changing ``publish_frequency``, ``ignore_timestamp`` or ``frame_prefix`` while the node runs has no effect,
  and ``publish_frequency`` accepts invalid values, like 0.
* When the URDF changes, the fixed joints that were removed stay on ``/tf_static``.
* The C++ API documentation of ``publishTransforms()`` and ``publishFixedTransforms()`` names the topics ``/tf2`` and ``/tf2_static``: they are ``/tf`` and ``/tf_static``.
