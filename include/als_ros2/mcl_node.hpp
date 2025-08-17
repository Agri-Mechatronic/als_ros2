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

#ifndef ALS_ROS2__MCL_NODE_HPP_
#define ALS_ROS2__MCL_NODE_HPP_

#include <memory>
#include <vector>
#include <random>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "std_srvs/srv/empty.hpp"

#include "als_ros2/pose.hpp"
#include "als_ros2/particle.hpp"

namespace als_ros2
{

class MCLNode : public rclcpp::Node
{
public:
  explicit MCLNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ROS 2 interfaces
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particlecloud_pub_;
  
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr global_localization_srv_;
  
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  
  rclcpp::TimerBase::SharedPtr timer_;

  // Data storage
  std::vector<Particle> particles_;
  std::vector<Particle> gl_particles_;
  std::vector<std::pair<int, int>> free_cells_;
  
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  
  Pose current_pose_;
  Pose previous_odom_pose_;
  Pose current_odom_pose_;
  
  // Map data
  double map_resolution_;
  Pose map_origin_;
  int map_width_, map_height_;
  std::vector<std::vector<double>> distance_transform_;
  
  // State flags
  bool got_map_;
  bool got_scan_;
  bool got_odom_;
  bool is_initialized_;
  bool is_converged_;
  bool use_gl_pose_sampler_;
  bool use_mrf_failure_detector_;
  
  // Algorithm parameters
  int num_particles_;
  double resample_alpha_;
  double odom_alpha1_, odom_alpha2_, odom_alpha3_, odom_alpha4_;
  double z_hit_, z_rand_, sigma_hit_;
  double laser_min_range_, laser_max_range_;
  int max_beams_;
  int downsample_factor_;
  double convergence_max_cov_xy_;
  double convergence_max_cov_yaw_;
  int min_updates_before_converged_;
  int updates_since_converged_;
  
  // Failure detection
  double failure_likelihood_threshold_;
  int failure_consecutive_count_;
  int failure_max_consecutive_;
  double failure_rolling_avg_;
  double failure_alpha_;
  
  // Frame IDs
  std::string global_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string laser_frame_id_;
  
  // Random number generation
  std::mt19937 rng_;
  std::uniform_real_distribution<double> uniform_dist_;
  std::normal_distribution<double> normal_dist_;
  
  // Current covariance for convergence checking
  std::array<double, 3> current_covariance_;
  
  // Callbacks
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void globalLocalizationCallback(
    const std_srvs::srv::Empty::Request::SharedPtr request,
    std_srvs::srv::Empty::Response::SharedPtr response);
  void timerCallback();
  
  // Core algorithm functions
  void initializeParticles();
  void updateParticlesByMotionModel();
  void calculateLikelihoodsByMeasurementModel();
  void resampleParticles();
  void estimatePose();
  void broadcastTF();
  void checkConvergence();
  void checkFailure();
  void performGlobalLocalization();
  void publishPose();
  void publishParticleCloud();
  
  // Utility functions
  void computeDistanceTransform();
  double calculateLikelihoodFieldModel(const Pose & pose, double range, double angle);
  void xy2uv(double x, double y, int * u, int * v) const;
  bool onMap(int u, int v) const;
  double wrapAngle(double angle) const;
  void normalizeWeights();
  double calculateEffectiveSampleSize() const;
  void lowVarianceResampling();
  
  // Parameter handling
  void declareParameters();
  void loadParameters();
  
  // Initialization
  void waitForData();
  void resolveLaserFrame();
};

}  // namespace als_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(als_ros2::MCLNode)

#endif  // ALS_ROS2__MCL_NODE_HPP_
