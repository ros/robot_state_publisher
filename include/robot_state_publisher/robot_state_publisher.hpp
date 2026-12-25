// Copyright (c) 2008, Willow Garage, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/* Author: Wim Meeussen */

#ifndef ROBOT_STATE_PUBLISHER__ROBOT_STATE_PUBLISHER_HPP_
#define ROBOT_STATE_PUBLISHER__ROBOT_STATE_PUBLISHER_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "kdl/segment.hpp"
#include "kdl/tree.hpp"
#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/time.hpp"
#include "robot_state_publisher/visibility_control.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "urdf/model.hpp"

namespace robot_state_publisher
{

using MimicMap = std::map<std::string, urdf::JointMimicSharedPtr>;

/// A class that represents a mapping between a KDL segment and its root and tip.
class SegmentPair final
{
public:
  /// Constructor
  explicit SegmentPair(
    const KDL::Segment & p_segment,
    const std::string & p_root,
    const std::string & p_tip)
  : segment(p_segment), root(p_root), tip(p_tip) {}

  KDL::Segment segment;  ///< The KDL segment
  std::string root;  ///< The name of the root element to which this link is attached
  std::string tip;  ///< The name of the element
};

/// The class that contains all of the functionality of the RobotStatePublisher ROS 2 node.
class RobotStatePublisher : public rclcpp::Node
{
public:
  /// Constructor
  ROBOT_STATE_PUBLISHER_PUBLIC
  explicit RobotStatePublisher(const rclcpp::NodeOptions & options);

protected:
  /// Parse a URDF into a URDF model and a KDL tree.
  /**
   * \param[in] urdf_xml The string representing the URDF XML.
   * \param[out] model The URDF model, filled from urdf_xml.
   * \return The KDL tree of the robot.
   * \throws std::runtime_error if the URDF can't be parsed, or converted to a KDL tree.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  KDL::Tree parseURDF(const std::string & urdf_xml, urdf::Model & model);

  /// Setup the URDF for use.
  /**
   * This method first parses the URDF into an internal representation.
   * Based on that representation, it then generates the list of joint segments
   * and mimic pairs that it needs during runtime.  Finally, it publishes
   * the text of the URDF to the network on the /robot_description topic.
   *
   * \param[in] urdf_xml The string representing the URDF XML.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void setupURDF(const std::string & urdf_xml);

  /// Recursive method to add all children to the internal segment list.
  /**
   *
   * \param[in] model The URDF model, to find the type of the joints.
   * \param[in] segment An iterator to the SegmentMap to add to the internal segment list.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void addChildren(
    const urdf::Model & model,
    const KDL::SegmentMap::const_iterator segment);

  /// Publish the transforms of the moving joints to /tf.
  /**
   * This method is called by callbackJointState() when new transforms are available and need to be published.
   *
   * \param[in] joint_positions A map of joint names to joint positions.
   * \param[in] time The time at which the joint positions were recorded.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void publishTransforms(
    const std::map<std::string, double> & joint_positions,
    const builtin_interfaces::msg::Time & time);

  /// Publish the transforms of the fixed joints to /tf_static.
  /**
   * This method is called at startup, and when the URDF changes.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void publishFixedTransforms();

  /// The callback that is called when a new JointState message is received.
  /**
   * This method examines the incoming JointStates and applies a series of checks to
   * see if new transforms should be published.  If so, it calls publishTransforms() to do so.
   *
   * \param[in] state The JointState message that was delivered.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void callbackJointState(const sensor_msgs::msg::JointState::ConstSharedPtr state);

  /// The callback that is called to check that new parameters are valid.
  /**
   * This allows the class to reject parameter updates that are invalid.
   *
   * \param[in] parameters The vector of parameters that are going to change.
   * \return SetParametersResult with successful set to true on success, false otherwise.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  rcl_interfaces::msg::SetParametersResult parameterUpdate(
    const std::vector<rclcpp::Parameter> & parameters);

  /// The callback that is called when parameters on the node are changed.
  /**
   * This allows the class to dynamically react to changes in parameters.
   *
   * \param[in] event The parameter change event that occurred.
   */
  ROBOT_STATE_PUBLISHER_PUBLIC
  void onParameterEvent(std::shared_ptr<const rcl_interfaces::msg::ParameterEvent> event);

  /// A map of dynamic segment names to SegmentPair structures
  std::map<std::string, SegmentPair> segments_;

  /// A map of fixed segment names to SegmentPair structures
  std::map<std::string, SegmentPair> segments_fixed_;

  /// A pointer to the tf2 TransformBroadcaster
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  /// A pointer to the tf2 StaticTransformBroadcaster
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  /// A pointer to the ROS 2 publisher for the robot_description
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr description_pub_;

  /// A pointer to the ROS 2 subscription for the robot_description,
  /// when use_robot_description_topic_ is true
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;

  /// Whether to use the robot_description from a topic instead of a parameter
  bool use_robot_description_topic_;

  /// A pointer to the ROS 2 subscription for the joint states
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  /// The last time a joint state message was received
  rclcpp::Time last_callback_time_;

  /// A map between a joint name and the last time its state was published
  std::map<std::string, builtin_interfaces::msg::Time> last_publish_time_;

  /// A map of the mimic joints that should be published
  MimicMap mimic_;

  /// Cached value of the publish_frequency parameter
  double publish_frequency_;

  /// Cached value of the ignore_timestamp parameter
  bool ignore_timestamp_;

  /// Cached value of the frame_prefix parameter
  std::string frame_prefix_;

  /// The parameter event callback that will be called when a parameter is changed
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  /// The parameter event callback that will be called when a parameter is changed
  std::shared_ptr<rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent,
    std::allocator<void>>> parameter_subscription_;
};

}  // namespace robot_state_publisher

#endif  // ROBOT_STATE_PUBLISHER__ROBOT_STATE_PUBLISHER_HPP_
