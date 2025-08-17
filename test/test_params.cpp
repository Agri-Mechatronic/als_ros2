/****************************************************************************
 * als_ros2: An Advanced Localization System for ROS 2 use with 2D LiDAR
 * Copyright (C) 2024
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 ****************************************************************************/

#include <gtest/gtest.h>
#include <memory>

#include "als_ros2/mcl_node.hpp"
#include "rclcpp/rclcpp.hpp"


class TestMCLNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
  }
};

TEST_F(TestMCLNode, test_node_construction)
{
  auto node = std::make_shared<als_ros2::MCLNode>();
  EXPECT_TRUE(node != nullptr);
}

TEST_F(TestMCLNode, test_parameter_declaration)
{
  auto node = std::make_shared<als_ros2::MCLNode>();
  
  // Test that parameters are declared and accessible
  EXPECT_TRUE(node->has_parameter("global_frame_id"));
  EXPECT_TRUE(node->has_parameter("odom_frame_id"));
  EXPECT_TRUE(node->has_parameter("base_frame_id"));
  EXPECT_TRUE(node->has_parameter("num_particles"));
  EXPECT_TRUE(node->has_parameter("resample_alpha"));
  EXPECT_TRUE(node->has_parameter("odom_alpha1"));
  EXPECT_TRUE(node->has_parameter("z_hit"));
  EXPECT_TRUE(node->has_parameter("sigma_hit"));
}

TEST_F(TestMCLNode, test_parameter_values)
{
  auto node = std::make_shared<als_ros2::MCLNode>();
  
  // Test default parameter values
  EXPECT_EQ(node->get_parameter("global_frame_id").as_string(), "map");
  EXPECT_EQ(node->get_parameter("odom_frame_id").as_string(), "odom");
  EXPECT_EQ(node->get_parameter("base_frame_id").as_string(), "base_link");
  EXPECT_EQ(node->get_parameter("num_particles").as_int(), 2000);
  EXPECT_DOUBLE_EQ(node->get_parameter("resample_alpha").as_double(), 0.5);
  EXPECT_DOUBLE_EQ(node->get_parameter("odom_alpha1").as_double(), 0.2);
  EXPECT_DOUBLE_EQ(node->get_parameter("z_hit").as_double(), 0.95);
  EXPECT_DOUBLE_EQ(node->get_parameter("sigma_hit").as_double(), 0.2);
}

TEST_F(TestMCLNode, test_parameter_setting)
{
  auto node = std::make_shared<als_ros2::MCLNode>();
  
  // Test setting parameters
  node->set_parameter(rclcpp::Parameter("num_particles", 1000));
  node->set_parameter(rclcpp::Parameter("resample_alpha", 0.3));
  
  EXPECT_EQ(node->get_parameter("num_particles").as_int(), 1000);
  EXPECT_DOUBLE_EQ(node->get_parameter("resample_alpha").as_double(), 0.3);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
