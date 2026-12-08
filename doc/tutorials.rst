Tutorial
========

This tutorial publishes the state of a small arm: a base with a laser, two joints, and a gripper with two fingers.
It checks the transforms with ``tf2_echo``, shows the arm in RViz, and starts it from a launch file.

.. code-block:: console

   $ sudo apt install ros-rolling-robot-state-publisher ros-rolling-joint-state-publisher ros-rolling-rviz2 ros-rolling-tf2-ros

Open a new terminal for each command that keeps running, and source ROS 2 in each one.
Run all the commands in the same directory.

1. Write the URDF
-----------------

Save this as ``arm.urdf``:

.. code-block:: xml

   <?xml version="1.0"?>
   <robot name="arm">
     <material name="grey"><color rgba="0.6 0.6 0.6 1"/></material>
     <material name="blue"><color rgba="0.2 0.4 0.8 1"/></material>
     <material name="orange"><color rgba="0.9 0.5 0.1 1"/></material>

     <link name="base_link">
       <visual>
         <geometry><cylinder length="0.1" radius="0.15"/></geometry>
         <material name="grey"/>
       </visual>
     </link>
     <link name="laser_link">
       <visual>
         <geometry><box size="0.05 0.05 0.05"/></geometry>
         <material name="orange"/>
       </visual>
     </link>
     <link name="upper_arm">
       <visual>
         <origin xyz="0 0 0.25"/>
         <geometry><box size="0.05 0.05 0.5"/></geometry>
         <material name="blue"/>
       </visual>
     </link>
     <link name="forearm">
       <visual>
         <origin xyz="0 0 0.2"/>
         <geometry><box size="0.04 0.04 0.4"/></geometry>
         <material name="blue"/>
       </visual>
     </link>
     <link name="tool_link"/>
     <link name="left_finger">
       <visual>
         <origin xyz="0 0 0.03"/>
         <geometry><box size="0.01 0.01 0.06"/></geometry>
         <material name="grey"/>
       </visual>
     </link>
     <link name="right_finger">
       <visual>
         <origin xyz="0 0 0.03"/>
         <geometry><box size="0.01 0.01 0.06"/></geometry>
         <material name="grey"/>
       </visual>
     </link>

     <!-- Fixed joints, published once on /tf_static -->
     <joint name="laser_joint" type="fixed">
       <parent link="base_link"/>
       <child link="laser_link"/>
       <origin xyz="0.1 0 0.075"/>
     </joint>
     <joint name="tool_joint" type="fixed">
       <parent link="forearm"/>
       <child link="tool_link"/>
       <origin xyz="0 0 0.4"/>
     </joint>

     <!-- Moving joints, published on /tf from /joint_states -->
     <joint name="shoulder" type="revolute">
       <parent link="base_link"/>
       <child link="upper_arm"/>
       <origin xyz="0 0 0.05"/>
       <axis xyz="0 0 1"/>
       <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
     </joint>
     <joint name="elbow" type="revolute">
       <parent link="upper_arm"/>
       <child link="forearm"/>
       <origin xyz="0 0 0.5"/>
       <axis xyz="0 1 0"/>
       <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
     </joint>
     <joint name="left_finger_joint" type="prismatic">
       <parent link="tool_link"/>
       <child link="left_finger"/>
       <axis xyz="0 1 0"/>
       <limit lower="0" upper="0.04" effort="10" velocity="1"/>
     </joint>
     <!-- right_finger_joint follows left_finger_joint, it is not in /joint_states -->
     <joint name="right_finger_joint" type="prismatic">
       <parent link="tool_link"/>
       <child link="right_finger"/>
       <axis xyz="0 1 0"/>
       <limit lower="-0.04" upper="0" effort="10" velocity="1"/>
       <mimic joint="left_finger_joint" multiplier="-1"/>
     </joint>
   </robot>

It has:

* two fixed joints: ``laser_joint`` and ``tool_joint``;
* three moving joints: ``shoulder`` and ``elbow`` turn, and ``left_finger_joint`` slides;
* a mimic joint: ``right_finger_joint`` moves as ``left_finger_joint``, the other way.

.. image:: images/tf_tree.svg
   :alt: The links of the arm, connected by fixed, moving and mimic joints.

2. Start robot_state_publisher
------------------------------

.. code-block:: console

   $ ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat arm.urdf)"
   [INFO] [robot_state_publisher]: Robot initialized

It publishes the fixed joints on ``/tf_static`` at once:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link laser_link
   At time 0.0
   - Translation: [0.100, 0.000, 0.075]
   - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
   ...

Stop ``tf2_echo`` with ``Ctrl+C``. The moving joints are not published yet: they need the positions of the joints.

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link tool_link
   [INFO] [tf2_echo]: Waiting for transform base_link ->  tool_link: Could not find a connection between 'base_link' and 'tool_link' because they are not part of the same tree.Tf has two or more unconnected trees.

3. Publish the joint positions
------------------------------

Publish the positions of the three moving joints: the shoulder turns 90 degrees, the elbow 45 degrees, and the fingers open by 2 cm.
``stamp: now`` gives the message the current time: without a stamp, ``robot_state_publisher`` ignores it, with a warning.

.. code-block:: console

   $ ros2 topic pub -r 10 /joint_states sensor_msgs/msg/JointState "{header: {stamp: now}, name: [shoulder, elbow, left_finger_joint], position: [1.5708, 0.7854, 0.02]}"

Now the tool has a pose:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link tool_link
   - Translation: [-0.000, 0.283, 0.833]
   - Rotation: in Quaternion (xyzw) [-0.271, 0.271, 0.653, 0.653]
   - Rotation: in RPY (radian) [0.000, 0.785, 1.571]
   ...

The tool is 0.05 + 0.5 = 0.55 m up to the elbow, then 0.4 m along the forearm, tilted by 45 degrees: 0.283 m up and 0.283 m forward.
The shoulder turned this forward direction from ``x`` to ``y``.

``right_finger_joint`` is not in the message, but it follows ``left_finger_joint``, with the multiplier -1:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo tool_link right_finger
   - Translation: [0.000, -0.020, 0.000]
   ...

4. See the arm in RViz
----------------------

.. code-block:: console

   $ rviz2

In RViz:

* in ``Global Options``, set ``Fixed Frame`` to ``base_link``;
* click ``Add``, and add a ``RobotModel``. Set its ``Description Topic`` to ``/robot_description``;
* click ``Add``, and add a ``TF``.

.. image:: images/rviz_arm.png
   :alt: The arm of the tutorial in RViz, with the frames of its links
   :width: 600

``robot_state_publisher`` publishes the URDF on ``/robot_description``: RViz reads the shape of the robot from it.
Change the positions in ``ros2 topic pub``, and the arm moves.

Stop ``ros2 topic pub``, ``robot_state_publisher`` and RViz with ``Ctrl+C``.

5. Use a launch file
--------------------

Save this as ``arm.launch.py``, next to ``arm.urdf``:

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
           Node(
               package='joint_state_publisher',
               executable='joint_state_publisher',
           ),
       ])

``joint_state_publisher`` publishes all the moving joints of the URDF on ``/joint_states``, at 0.
With ``joint_state_publisher_gui`` instead, a window with a slider for each joint moves the arm.

.. code-block:: console

   $ ros2 launch ./arm.launch.py

With all the joints at 0, the arm is straight up:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link tool_link
   - Translation: [0.000, 0.000, 0.950]
   ...

Stop the launch file with ``Ctrl+C``.

6. Publish two robots
---------------------

Two robots with the same URDF have the same frame names: they need a ``frame_prefix``.
Each one also gets its own namespace, for its ``joint_states`` and ``robot_description``.
Save this as ``two.launch.py``:

.. code-block:: python

   import os

   from launch import LaunchDescription
   from launch_ros.actions import Node


   def generate_launch_description():
       urdf_file = os.path.join(os.path.dirname(__file__), 'arm.urdf')
       with open(urdf_file, 'r') as f:
           robot_description = f.read()

       nodes = []
       for robot in ['robot1', 'robot2']:
           nodes.append(Node(
               package='robot_state_publisher',
               executable='robot_state_publisher',
               namespace=robot,
               parameters=[{'robot_description': robot_description,
                            'frame_prefix': robot + '/'}],
           ))
           nodes.append(Node(
               package='joint_state_publisher',
               executable='joint_state_publisher',
               namespace=robot,
           ))
       return LaunchDescription(nodes)

.. code-block:: console

   $ ros2 launch ./two.launch.py

The frames of each robot have its prefix, on the same ``/tf``:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo robot1/base_link robot1/tool_link
   - Translation: [0.000, 0.000, 0.950]
   ...
   $ ros2 topic list
   /parameter_events
   /robot1/joint_states
   /robot1/robot_description
   /robot2/joint_states
   /robot2/robot_description
   /rosout
   /tf
   /tf_static

The two robots are not connected: to place them in the world, publish a transform from a world frame to ``robot1/base_link`` and ``robot2/base_link``.
