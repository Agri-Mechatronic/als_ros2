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

#ifndef ALS_ROS2__POSE_HPP_
#define ALS_ROS2__POSE_HPP_

#include <cmath>

namespace als_ros2
{

class Pose
{
private:
  double x_, y_, yaw_;

  void normalizeYaw()
  {
    while (yaw_ < -M_PI) {
      yaw_ += 2.0 * M_PI;
    }
    while (yaw_ > M_PI) {
      yaw_ -= 2.0 * M_PI;
    }
  }

public:
  Pose() : x_(0.0), y_(0.0), yaw_(0.0) {}

  Pose(double x, double y, double yaw) : x_(x), y_(y), yaw_(yaw)
  {
    normalizeYaw();
  }

  ~Pose() = default;

  // Getters
  inline double getX() const { return x_; }
  inline double getY() const { return y_; }
  inline double getYaw() const { return yaw_; }

  // Setters
  inline void setX(double x) { x_ = x; }
  inline void setY(double y) { y_ = y; }
  inline void setYaw(double yaw) { yaw_ = yaw; normalizeYaw(); }
  inline void setPose(double x, double y, double yaw)
  {
    x_ = x;
    y_ = y;
    yaw_ = yaw;
    normalizeYaw();
  }

  // Utility functions
  inline double distanceTo(const Pose & other) const
  {
    double dx = x_ - other.x_;
    double dy = y_ - other.y_;
    return std::sqrt(dx * dx + dy * dy);
  }

  inline double angleTo(const Pose & other) const
  {
    return std::atan2(other.y_ - y_, other.x_ - x_);
  }
};

}  // namespace als_ros2

#endif  // ALS_ROS2__POSE_HPP_
