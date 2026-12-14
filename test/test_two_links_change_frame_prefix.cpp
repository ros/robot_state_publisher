// Copyright (c) 2026, Open Source Robotics Foundation, Inc.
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
//    * Neither the name of the copyright holder nor the names of its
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


#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

static constexpr double EPS = 0.01;

// Wait until the buffer can transform between the two frames
static bool waitForTransform(
  tf2_ros::Buffer & buffer, const std::string & target, const std::string & source)
{
  for (unsigned int i = 0; i < 100; ++i) {
    if (buffer.canTransform(target, source, rclcpp::Time())) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return false;
}

TEST(test_publisher, test_change_frame_prefix)
{
  auto node = rclcpp::Node::make_shared("rsp_test_two_links_change_frame_prefix");
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

  {
    tf2_ros::Buffer buffer(clock);
    tf2_ros::TransformListener tfl(buffer, *node, true);
    ASSERT_TRUE(waitForTransform(buffer, "link1", "link2"));
  }

  auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(
    node, "robot_state_publisher");
  ASSERT_TRUE(parameters_client->wait_for_service(std::chrono::seconds(10)));

  std::vector<rcl_interfaces::msg::SetParametersResult> set_parameters_result =
    parameters_client->set_parameters(
    {rclcpp::Parameter("frame_prefix", "prefix/")}, std::chrono::milliseconds(500));
  ASSERT_EQ(set_parameters_result.size(), 1u);
  ASSERT_TRUE(set_parameters_result[0].successful);

  // A listener that starts now only gets the fixed joints with the new prefix
  tf2_ros::Buffer buffer(clock);
  tf2_ros::TransformListener tfl(buffer, *node, true);
  ASSERT_TRUE(waitForTransform(buffer, "prefix/link1", "prefix/link2"));
  geometry_msgs::msg::TransformStamped t =
    buffer.lookupTransform("prefix/link1", "prefix/link2", rclcpp::Time());
  EXPECT_NEAR(t.transform.translation.x, 5.0, EPS);
  EXPECT_FALSE(buffer.canTransform("link1", "link2", rclcpp::Time()));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);

  int res = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return res;
}
