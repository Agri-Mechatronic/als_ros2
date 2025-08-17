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

#ifndef ALS_ROS2__PARTICLE_HPP_
#define ALS_ROS2__PARTICLE_HPP_

#include "als_ros2/pose.hpp"

namespace als_ros2
{

class Particle
{
private:
  Pose pose_;
  double weight_;

public:
  Particle() : pose_(0.0, 0.0, 0.0), weight_(0.0) {}

  Particle(double x, double y, double yaw, double weight)
  : pose_(x, y, yaw), weight_(weight) {}

  Particle(const Pose & pose, double weight) : pose_(pose), weight_(weight) {}

  ~Particle() = default;

  // Getters
  inline double getX() const { return pose_.getX(); }
  inline double getY() const { return pose_.getY(); }
  inline double getYaw() const { return pose_.getYaw(); }
  inline const Pose & getPose() const { return pose_; }
  inline double getWeight() const { return weight_; }

  // Setters
  inline void setX(double x) { pose_.setX(x); }
  inline void setY(double y) { pose_.setY(y); }
  inline void setYaw(double yaw) { pose_.setYaw(yaw); }
  inline void setPose(double x, double y, double yaw) { pose_.setPose(x, y, yaw); }
  inline void setPose(const Pose & pose) { pose_ = pose; }
  inline void setWeight(double weight) { weight_ = weight; }
};

}  // namespace als_ros2

#endif  // ALS_ROS2__PARTICLE_HPP_
