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

#include "als_ros2/mcl_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace als_ros2
{

MCLNode::MCLNode(const rclcpp::NodeOptions & options)
: Node("mcl_node", options),
  got_map_(false),
  got_scan_(false),
  got_odom_(false),
  is_initialized_(false),
  is_converged_(false),
  use_gl_pose_sampler_(true),
  use_mrf_failure_detector_(true),
  num_particles_(2000),
  resample_alpha_(0.5),
  odom_alpha1_(0.2),
  odom_alpha2_(0.2),
  odom_alpha3_(0.2),
  odom_alpha4_(0.2),
  z_hit_(0.95),
  z_rand_(0.05),
  sigma_hit_(0.2),
  laser_min_range_(0.1),
  laser_max_range_(30.0),
  max_beams_(30),
  downsample_factor_(1),
  convergence_max_cov_xy_(0.1),
  convergence_max_cov_yaw_(0.1),
  min_updates_before_converged_(10),
  updates_since_converged_(0),
  failure_likelihood_threshold_(0.1),
  failure_consecutive_count_(0),
  failure_max_consecutive_(5),
  failure_rolling_avg_(0.0),
  failure_alpha_(0.1),
  global_frame_id_("map"),
  odom_frame_id_("odom"),
  base_frame_id_("base_link"),
  laser_frame_id_(""),
  rng_(std::chrono::steady_clock::now().time_since_epoch().count()),
  uniform_dist_(0.0, 1.0),
  normal_dist_(0.0, 1.0)
{
  declareParameters();
  loadParameters();
  
  // Initialize TF
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  
  // Create subscriptions with QoS
  auto scan_qos = rclcpp::SensorDataQoS();
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", scan_qos,
    std::bind(&MCLNode::scanCallback, this, std::placeholders::_1));
    
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "map", rclcpp::SystemDefaultsQoS(),
    std::bind(&MCLNode::mapCallback, this, std::placeholders::_1));
    
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "odom", rclcpp::SystemDefaultsQoS(),
    std::bind(&MCLNode::odomCallback, this, std::placeholders::_1));
  
  // Create publishers
  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "amcl_pose", rclcpp::SystemDefaultsQoS());
    
  particlecloud_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
    "particlecloud", rclcpp::SystemDefaultsQoS());
  
  // Create service
  global_localization_srv_ = this->create_service<std_srvs::srv::Empty>(
    "global_localization",
    std::bind(&MCLNode::globalLocalizationCallback, this, 
              std::placeholders::_1, std::placeholders::_2));
  
  // Create timer for main loop
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&MCLNode::timerCallback, this));
  
  RCLCPP_INFO(this->get_logger(), "MCL Node initialized, waiting for data...");
}

void MCLNode::declareParameters()
{
  // Frame parameters
  this->declare_parameter("global_frame_id", "map");
  this->declare_parameter("odom_frame_id", "odom");
  this->declare_parameter("base_frame_id", "base_link");
  this->declare_parameter("laser_frame_id", "");
  
  // Algorithm parameters
  this->declare_parameter("use_gl_pose_sampler", true);
  this->declare_parameter("use_mrf_failure_detector", true);
  this->declare_parameter("num_particles", 2000);
  this->declare_parameter("resample_alpha", 0.5);
  
  // Motion model parameters
  this->declare_parameter("odom_alpha1", 0.2);
  this->declare_parameter("odom_alpha2", 0.2);
  this->declare_parameter("odom_alpha3", 0.2);
  this->declare_parameter("odom_alpha4", 0.2);
  
  // Sensor model parameters
  this->declare_parameter("z_hit", 0.95);
  this->declare_parameter("z_rand", 0.05);
  this->declare_parameter("sigma_hit", 0.2);
  this->declare_parameter("laser_min_range", 0.1);
  this->declare_parameter("laser_max_range", 30.0);
  this->declare_parameter("max_beams", 30);
  this->declare_parameter("downsample_factor", 1);
  
  // Convergence parameters
  this->declare_parameter("convergence_max_cov_xy", 0.1);
  this->declare_parameter("convergence_max_cov_yaw", 0.1);
  this->declare_parameter("min_updates_before_converged", 10);
  
  // Failure detection parameters
  this->declare_parameter("failure_likelihood_threshold", 0.1);
  this->declare_parameter("failure_max_consecutive", 5);
  this->declare_parameter("failure_alpha", 0.1);
  
  // Time parameters
  this->declare_parameter("use_sim_time", false);
}

void MCLNode::loadParameters()
{
  global_frame_id_ = this->get_parameter("global_frame_id").as_string();
  odom_frame_id_ = this->get_parameter("odom_frame_id").as_string();
  base_frame_id_ = this->get_parameter("base_frame_id").as_string();
  laser_frame_id_ = this->get_parameter("laser_frame_id").as_string();
  
  use_gl_pose_sampler_ = this->get_parameter("use_gl_pose_sampler").as_bool();
  use_mrf_failure_detector_ = this->get_parameter("use_mrf_failure_detector").as_bool();
  num_particles_ = this->get_parameter("num_particles").as_int();
  resample_alpha_ = this->get_parameter("resample_alpha").as_double();
  
  odom_alpha1_ = this->get_parameter("odom_alpha1").as_double();
  odom_alpha2_ = this->get_parameter("odom_alpha2").as_double();
  odom_alpha3_ = this->get_parameter("odom_alpha3").as_double();
  odom_alpha4_ = this->get_parameter("odom_alpha4").as_double();
  
  z_hit_ = this->get_parameter("z_hit").as_double();
  z_rand_ = this->get_parameter("z_rand").as_double();
  sigma_hit_ = this->get_parameter("sigma_hit").as_double();
  laser_min_range_ = this->get_parameter("laser_min_range").as_double();
  laser_max_range_ = this->get_parameter("laser_max_range").as_double();
  max_beams_ = this->get_parameter("max_beams").as_int();
  downsample_factor_ = this->get_parameter("downsample_factor").as_int();
  
  convergence_max_cov_xy_ = this->get_parameter("convergence_max_cov_xy").as_double();
  convergence_max_cov_yaw_ = this->get_parameter("convergence_max_cov_yaw").as_double();
  min_updates_before_converged_ = this->get_parameter("min_updates_before_converged").as_int();
  
  failure_likelihood_threshold_ = this->get_parameter("failure_likelihood_threshold").as_double();
  failure_max_consecutive_ = this->get_parameter("failure_max_consecutive").as_int();
  failure_alpha_ = this->get_parameter("failure_alpha").as_double();
}

void MCLNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  latest_scan_ = msg;
  if (!got_scan_) {
    got_scan_ = true;
    resolveLaserFrame();
  }
}

void MCLNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  map_ = msg;
  map_resolution_ = msg->info.resolution;
  map_width_ = msg->info.width;
  map_height_ = msg->info.height;
  
  map_origin_.setX(msg->info.origin.position.x);
  map_origin_.setY(msg->info.origin.position.y);
  map_origin_.setYaw(std::atan2(2.0 * (msg->info.origin.orientation.w * msg->info.origin.orientation.z + msg->info.origin.orientation.x * msg->info.origin.orientation.y), 1.0 - 2.0 * (msg->info.origin.orientation.y * msg->info.origin.orientation.y + msg->info.origin.orientation.z * msg->info.origin.orientation.z)));
  
  // Extract free cells
  free_cells_.clear();
  for (int i = 0; i < map_height_; ++i) {
    for (int j = 0; j < map_width_; ++j) {
      int index = i * map_width_ + j;
      if (msg->data[index] == 0) {  // Free space
        free_cells_.emplace_back(j, i);
      }
    }
  }
  
  // Compute distance transform for likelihood field model
  computeDistanceTransform();
  
  if (!got_map_) {
    got_map_ = true;
    RCLCPP_INFO(this->get_logger(), "Map received: %dx%d, %zu free cells", 
                map_width_, map_height_, free_cells_.size());
  }
}

void MCLNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_odom_ = msg;
  
  previous_odom_pose_ = current_odom_pose_;
  current_odom_pose_.setX(msg->pose.pose.position.x);
  current_odom_pose_.setY(msg->pose.pose.position.y);
  current_odom_pose_.setYaw(std::atan2(2.0 * (msg->pose.pose.orientation.w * msg->pose.pose.orientation.z + msg->pose.pose.orientation.x * msg->pose.pose.orientation.y), 1.0 - 2.0 * (msg->pose.pose.orientation.y * msg->pose.pose.orientation.y + msg->pose.pose.orientation.z * msg->pose.pose.orientation.z)));
  if (!got_odom_) {
    got_odom_ = true;
    previous_odom_pose_ = current_odom_pose_;
  }
}

void MCLNode::globalLocalizationCallback(
  const std_srvs::srv::Empty::Request::SharedPtr,
  std_srvs::srv::Empty::Response::SharedPtr)
{
  RCLCPP_INFO(this->get_logger(), "Global localization requested");
  performGlobalLocalization();
}

void MCLNode::timerCallback()
{
  if (!is_initialized_) {
    waitForData();
    return;
  }
  
  if (!latest_scan_ || !latest_odom_) {
    return;
  }
  
  // Main MCL update loop
  updateParticlesByMotionModel();
  calculateLikelihoodsByMeasurementModel();
  resampleParticles();
  estimatePose();
  checkConvergence();
  
  if (use_mrf_failure_detector_) {
    checkFailure();
  }
  
  // Publish results
  publishPose();
  publishParticleCloud();
  broadcastTF();
}

void MCLNode::waitForData()
{
  if (got_map_ && got_scan_ && got_odom_) {
    initializeParticles();
    is_initialized_ = true;
    RCLCPP_INFO(this->get_logger(), "MCL initialized with %d particles", num_particles_);
  }
}

void MCLNode::resolveLaserFrame()
{
  if (laser_frame_id_.empty()) {
    // Try to resolve from TF
    try {
      auto transform = tf_buffer_->lookupTransform(
        base_frame_id_, "laser", rclcpp::Time(0));
      laser_frame_id_ = "laser";
    } catch (tf2::TransformException & ex) {
      try {
        auto transform = tf_buffer_->lookupTransform(
          base_frame_id_, "base_scan", rclcpp::Time(0));
        laser_frame_id_ = "base_scan";
      } catch (tf2::TransformException & ex2) {
        laser_frame_id_ = base_frame_id_;  // Fallback
        RCLCPP_WARN(this->get_logger(), 
                    "Could not resolve laser frame, using base_frame_id");
      }
    }
  }
}

void MCLNode::initializeParticles()
{
  particles_.resize(num_particles_);
  performGlobalLocalization();
}

void MCLNode::performGlobalLocalization()
{
  if (free_cells_.empty()) {
    RCLCPP_WARN(this->get_logger(), "No free cells available for global localization");
    return;
  }
  
  std::uniform_int_distribution<int> cell_dist(0, free_cells_.size() - 1);
  
  for (int i = 0; i < num_particles_; ++i) {
    // Sample random free cell
    int cell_idx = cell_dist(rng_);
    int u = free_cells_[cell_idx].first;
    int v = free_cells_[cell_idx].second;
    
    // Convert to world coordinates with sub-cell noise
    double x = map_origin_.getX() + (u + uniform_dist_(rng_)) * map_resolution_;
    double y = map_origin_.getY() + (v + uniform_dist_(rng_)) * map_resolution_;
    double yaw = uniform_dist_(rng_) * 2.0 * M_PI - M_PI;  // [-π, π]
    
    particles_[i].setPose(x, y, yaw);
    particles_[i].setWeight(1.0 / num_particles_);
  }
  
  is_converged_ = false;
  updates_since_converged_ = 0;
  RCLCPP_INFO(this->get_logger(), "Global localization performed");
}

void MCLNode::updateParticlesByMotionModel()
{
  if (!got_odom_) return;
  
  // Calculate odometry delta
  double delta_x = current_odom_pose_.getX() - previous_odom_pose_.getX();
  double delta_y = current_odom_pose_.getY() - previous_odom_pose_.getY();
  double delta_yaw = wrapAngle(current_odom_pose_.getYaw() - previous_odom_pose_.getYaw());
  
  double delta_trans = std::sqrt(delta_x * delta_x + delta_y * delta_y);
  double delta_rot1 = std::atan2(delta_y, delta_x);
  double delta_rot2 = wrapAngle(delta_yaw - delta_rot1);
  
  // Update each particle
  for (auto & particle : particles_) {
    double x = particle.getX();
    double y = particle.getY();
    double yaw = particle.getYaw();
    
    // Add noise to motion
    double delta_rot1_noisy = delta_rot1 + normal_dist_(rng_) * 
      (odom_alpha1_ * std::abs(delta_rot1) + odom_alpha2_ * delta_trans);
    double delta_trans_noisy = delta_trans + normal_dist_(rng_) * 
      (odom_alpha3_ * delta_trans + odom_alpha4_ * (std::abs(delta_rot1) + std::abs(delta_rot2)));
    double delta_rot2_noisy = delta_rot2 + normal_dist_(rng_) * 
      (odom_alpha1_ * std::abs(delta_rot2) + odom_alpha2_ * delta_trans);
    
    // Apply motion
    x += delta_trans_noisy * std::cos(yaw + delta_rot1_noisy);
    y += delta_trans_noisy * std::sin(yaw + delta_rot1_noisy);
    yaw = wrapAngle(yaw + delta_rot1_noisy + delta_rot2_noisy);
    
    particle.setPose(x, y, yaw);
  }
}

void MCLNode::calculateLikelihoodsByMeasurementModel()
{
  if (!latest_scan_ || !got_map_) return;
  
  // Reset weights
  for (auto & particle : particles_) {
    particle.setWeight(0.0);
  }
  
  // Process scan beams
  int step = std::max(1, static_cast<int>(latest_scan_->ranges.size() / max_beams_));
  step *= downsample_factor_;
  
  for (size_t i = 0; i < latest_scan_->ranges.size(); i += step) {
    double range = latest_scan_->ranges[i];
    
    // Skip invalid ranges
    if (range < laser_min_range_ || range > laser_max_range_) {
      continue;
    }
    
    double angle = latest_scan_->angle_min + i * latest_scan_->angle_increment;
    
    // Calculate likelihood for each particle
    for (auto & particle : particles_) {
      double likelihood = calculateLikelihoodFieldModel(particle.getPose(), range, angle);
      particle.setWeight(particle.getWeight() + std::log(likelihood));
    }
  }
  
  // Convert log weights back to probabilities
  double max_weight = std::numeric_limits<double>::lowest();
  for (const auto & particle : particles_) {
    max_weight = std::max(max_weight, particle.getWeight());
  }
  
  for (auto & particle : particles_) {
    particle.setWeight(std::exp(particle.getWeight() - max_weight));
  }
  
  normalizeWeights();
}

double MCLNode::calculateLikelihoodFieldModel(const Pose & pose, double range, double angle)
{
  // Calculate expected endpoint in world coordinates
  double sensor_x = pose.getX() + range * std::cos(pose.getYaw() + angle);
  double sensor_y = pose.getY() + range * std::sin(pose.getYaw() + angle);
  
  // Convert to map coordinates
  int u, v;
  xy2uv(sensor_x, sensor_y, &u, &v);
  
  if (!onMap(u, v)) {
    return z_rand_ / laser_max_range_;  // Random measurement
  }
  
  // Get distance to nearest obstacle
  double dist_to_obstacle = distance_transform_[v][u];
  
  // Calculate likelihood using Gaussian model
  double z_hit_prob = z_hit_ * std::exp(-0.5 * dist_to_obstacle * dist_to_obstacle / 
                                       (sigma_hit_ * sigma_hit_));
  double z_rand_prob = z_rand_ / laser_max_range_;
  
  return z_hit_prob + z_rand_prob;
}

void MCLNode::resampleParticles()
{
  double neff = calculateEffectiveSampleSize();
  
  if (neff < resample_alpha_ * num_particles_) {
    lowVarianceResampling();
  }
}

void MCLNode::lowVarianceResampling()
{
  std::vector<Particle> new_particles(num_particles_);
  
  double r = uniform_dist_(rng_) / num_particles_;
  double c = particles_[0].getWeight();
  int i = 0;
  
  for (int m = 0; m < num_particles_; ++m) {
    double u = r + m * (1.0 / num_particles_);
    
    while (u > c) {
      i++;
      c += particles_[i].getWeight();
    }
    
    new_particles[m] = particles_[i];
    new_particles[m].setWeight(1.0 / num_particles_);
  }
  
  particles_ = std::move(new_particles);
}

void MCLNode::estimatePose()
{
  if (particles_.empty()) return;
  
  // Calculate weighted mean
  double mean_x = 0.0, mean_y = 0.0, mean_yaw = 0.0;
  double total_weight = 0.0;
  
  for (const auto & particle : particles_) {
    double weight = particle.getWeight();
    mean_x += weight * particle.getX();
    mean_y += weight * particle.getY();
    
    // Handle angle wrapping for mean calculation
    double sin_yaw = weight * std::sin(particle.getYaw());
    double cos_yaw = weight * std::cos(particle.getYaw());
    mean_yaw += std::atan2(sin_yaw, cos_yaw);
    
    total_weight += weight;
  }
  
  if (total_weight > 0) {
    mean_x /= total_weight;
    mean_y /= total_weight;
    mean_yaw = wrapAngle(mean_yaw);
    
    current_pose_.setPose(mean_x, mean_y, mean_yaw);
  }
  
  // Calculate covariance
  double cov_xx = 0.0, cov_yy = 0.0, cov_xy = 0.0, cov_yaw_yaw = 0.0;
  
  for (const auto & particle : particles_) {
    double weight = particle.getWeight() / total_weight;
    double dx = particle.getX() - mean_x;
    double dy = particle.getY() - mean_y;
    double dyaw = wrapAngle(particle.getYaw() - mean_yaw);
    
    cov_xx += weight * dx * dx;
    cov_yy += weight * dy * dy;
    cov_xy += weight * dx * dy;
    cov_yaw_yaw += weight * dyaw * dyaw;
  }
  
  // Store covariance for convergence checking
  current_covariance_[0] = cov_xx;
  current_covariance_[1] = cov_yy;
  current_covariance_[2] = cov_yaw_yaw;
}

void MCLNode::checkConvergence()
{
  if (is_converged_) return;
  
  if (current_covariance_[0] < convergence_max_cov_xy_ &&
      current_covariance_[1] < convergence_max_cov_xy_ &&
      current_covariance_[2] < convergence_max_cov_yaw_) {
    updates_since_converged_++;
    
    if (updates_since_converged_ >= min_updates_before_converged_) {
      is_converged_ = true;
      RCLCPP_INFO(this->get_logger(), "MCL converged!");
    }
  } else {
    updates_since_converged_ = 0;
  }
}

void MCLNode::checkFailure()
{
  if (!is_converged_) return;
  
  // Calculate average likelihood
  double avg_likelihood = 0.0;
  for (const auto & particle : particles_) {
    avg_likelihood += particle.getWeight();
  }
  avg_likelihood /= particles_.size();
  
  // Update rolling average
  failure_rolling_avg_ = failure_alpha_ * avg_likelihood + 
                         (1.0 - failure_alpha_) * failure_rolling_avg_;
  
  if (failure_rolling_avg_ < failure_likelihood_threshold_) {
    failure_consecutive_count_++;
    
    if (failure_consecutive_count_ >= failure_max_consecutive_) {
      RCLCPP_WARN(this->get_logger(), "Failure detected, performing global relocalization");
      performGlobalLocalization();
      failure_consecutive_count_ = 0;
    }
  } else {
    failure_consecutive_count_ = 0;
  }
}

void MCLNode::computeDistanceTransform()
{
  if (!map_) return;
  
  distance_transform_.resize(map_height_, std::vector<double>(map_width_, std::numeric_limits<double>::max()));
  
  // Initialize with obstacle distances
  for (int i = 0; i < map_height_; ++i) {
    for (int j = 0; j < map_width_; ++j) {
      int index = i * map_width_ + j;
      if (map_->data[index] > 50) {  // Occupied
        distance_transform_[i][j] = 0.0;
      }
    }
  }
  
  // Simple distance transform (can be optimized with proper DT algorithm)
  for (int i = 0; i < map_height_; ++i) {
    for (int j = 0; j < map_width_; ++j) {
      if (distance_transform_[i][j] == 0.0) continue;
      
      double min_dist = std::numeric_limits<double>::max();
      for (int di = -3; di <= 3; ++di) {
        for (int dj = -3; dj <= 3; ++dj) {
          int ni = i + di;
          int nj = j + dj;
          if (ni >= 0 && ni < map_height_ && nj >= 0 && nj < map_width_) {
            if (distance_transform_[ni][nj] == 0.0) {
              double dist = std::sqrt(di * di + dj * dj) * map_resolution_;
              min_dist = std::min(min_dist, dist);
            }
          }
        }
      }
      distance_transform_[i][j] = min_dist;
    }
  }
}

void MCLNode::xy2uv(double x, double y, int * u, int * v) const
{
  double dx = x - map_origin_.getX();
  double dy = y - map_origin_.getY();
  
  // Rotate by map origin orientation
  double cos_yaw = std::cos(-map_origin_.getYaw());
  double sin_yaw = std::sin(-map_origin_.getYaw());
  double rx = dx * cos_yaw - dy * sin_yaw;
  double ry = dx * sin_yaw + dy * cos_yaw;
  
  *u = static_cast<int>(rx / map_resolution_);
  *v = static_cast<int>(ry / map_resolution_);
}

bool MCLNode::onMap(int u, int v) const
{
  return u >= 0 && u < map_width_ && v >= 0 && v < map_height_;
}

double MCLNode::wrapAngle(double angle) const
{
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

void MCLNode::normalizeWeights()
{
  double sum = 0.0;
  for (const auto & particle : particles_) {
    sum += particle.getWeight();
  }
  
  if (sum > 0) {
    for (auto & particle : particles_) {
      particle.setWeight(particle.getWeight() / sum);
    }
  }
}

double MCLNode::calculateEffectiveSampleSize() const
{
  double sum_sq = 0.0;
  for (const auto & particle : particles_) {
    double w = particle.getWeight();
    sum_sq += w * w;
  }
  
  return sum_sq > 0 ? 1.0 / sum_sq : 0.0;
}

void MCLNode::publishPose()
{
  auto pose_msg = geometry_msgs::msg::PoseWithCovarianceStamped();
  pose_msg.header.stamp = this->now();
  pose_msg.header.frame_id = global_frame_id_;
  
  pose_msg.pose.pose.position.x = current_pose_.getX();
  pose_msg.pose.pose.position.y = current_pose_.getY();
  pose_msg.pose.pose.position.z = 0.0;
  
  tf2::Quaternion q;
  q.setRPY(0, 0, current_pose_.getYaw());
  pose_msg.pose.pose.orientation = tf2::toMsg(q);
  
  // Set covariance matrix (6x6, but we only care about x, y, yaw)
  std::fill(pose_msg.pose.covariance.begin(), pose_msg.pose.covariance.end(), 0.0);
  pose_msg.pose.covariance[0] = current_covariance_[0];   // x-x
  pose_msg.pose.covariance[7] = current_covariance_[1];   // y-y
  pose_msg.pose.covariance[35] = current_covariance_[2];  // yaw-yaw
  
  pose_pub_->publish(pose_msg);
}

void MCLNode::publishParticleCloud()
{
  auto cloud_msg = geometry_msgs::msg::PoseArray();
  cloud_msg.header.stamp = this->now();
  cloud_msg.header.frame_id = global_frame_id_;
  
  for (const auto & particle : particles_) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = particle.getX();
    pose.position.y = particle.getY();
    pose.position.z = 0.0;
    
    tf2::Quaternion q;
    q.setRPY(0, 0, particle.getYaw());
    pose.orientation = tf2::toMsg(q);
    
    cloud_msg.poses.push_back(pose);
  }
  
  particlecloud_pub_->publish(cloud_msg);
}

void MCLNode::broadcastTF()
{
  if (!got_odom_) return;
  
  // Calculate map to odom transform
  // T_map_odom = T_map_base * T_odom_base^(-1)
  
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = this->now();
  transform.header.frame_id = global_frame_id_;
  transform.child_frame_id = odom_frame_id_;
  
  // T_map_base
  tf2::Transform T_map_base;
  T_map_base.setOrigin(tf2::Vector3(current_pose_.getX(), current_pose_.getY(), 0.0));
  tf2::Quaternion q_map_base;
  q_map_base.setRPY(0, 0, current_pose_.getYaw());
  T_map_base.setRotation(q_map_base);
  
  // T_odom_base
  tf2::Transform T_odom_base;
  T_odom_base.setOrigin(tf2::Vector3(current_odom_pose_.getX(), current_odom_pose_.getY(), 0.0));
  tf2::Quaternion q_odom_base;
  q_odom_base.setRPY(0, 0, current_odom_pose_.getYaw());
  T_odom_base.setRotation(q_odom_base);
  
  // T_map_odom = T_map_base * T_odom_base^(-1)
  tf2::Transform T_map_odom = T_map_base * T_odom_base.inverse();
  
  transform.transform = tf2::toMsg(T_map_odom);
  
  tf_broadcaster_->sendTransform(transform);
}

}  // namespace als_ros2
