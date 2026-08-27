/*
 * Copyright 2020 California  Institute  of Technology (“Caltech”)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * 
 *     http://www.apache.org/licenses/LICENSE-2.0
 * 
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef NODE_H_
#define NODE_H_

#include <x/vio/types.h>
#include <x/vio/vio.h>
#include <x_vio_ros/rviz_publisher.h>

#include "rclcpp/rclcpp.hpp"

#include <image_transport/image_transport.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#ifdef DUAL_THREAD
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#endif

namespace x
{
//! XIO ROS node interface
#include <chrono>
#include <functional>
#include <memory>
#include <string>

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class Node : public rclcpp::Node
{
public:
  Node();
  ~Node();
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu_msg_ptr);
  void visionImageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
  void visionMatchesCallback(const std_msgs::msg::Float64MultiArray::SharedPtr matches_ptr);
  void rangeCallback(const sensor_msgs::msg::Range::SharedPtr range_msg_ptr);
  void sunAngleCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr sun_angle_msg_ptr);
  void processVision();

private:
  x::Params params_;                   ///< User parameters
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  image_transport::Subscriber img_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr matches_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sun_angle_sub_;

  sensor_msgs::msg::Image::SharedPtr img_ptr_ = nullptr;
  std_msgs::msg::Float64MultiArray::SharedPtr matches_ptr_ = nullptr;

  /**
   * Publisher for pose with covariance at image rate.
   */
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_with_cov_image_rate_;

  /*
    Verbose publishers
  */
  image_transport::Publisher tracker_pub_;
  image_transport::Publisher track_manager_pub_;

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_with_cov_imu_rate_;

  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pub_tf_imu_rate_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pub_tf_image_rate_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_traj_imu_rate_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_traj_image_rate_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_state_imu_rate_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_state_image_rate_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cov_imu_rate_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cov_core_image_rate_;

  rvizPublisher rviz_publisher_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  VIO vio_;                        // XIO base instance
  unsigned int seq_ { 0 };
  unsigned int imu_seq_ { 0 };
  unsigned int img_seq_ { 0 };
  bool verbose_ { false };         // Verbose mode flag
  bool debug_ { false };           // Debug mode flag
  bool vio_lives_ { true };

#ifdef DUAL_THREAD
  std::atomic<bool> running_ { false };
  bool new_img_ = false;  ///< True when a new image is waiting to be processed by the visual thread
  std::mutex img_mutex_;
  std::condition_variable img_ready_condition_;
  std::thread visual_thread_;
#endif

  void loadParams();
  void initPublishersSubscribers();

  /**
   * Publish state content on ROS at image rate.
   *
   * @param[in] state Input state.
   */
  void publishImageRate(const State& state) const;

  void InitTrajMsgAtScale(visualization_msgs::msg::Marker& msg, const double scale) const;

  // -------------------------------------------------
  //            Verbose Functions
  // -------------------------------------------------
  /**
   * Publishes ROS messages at IMU rate.
   *
   * @param[in] state The state propagated with the last IMU message.
   */
  void publishImuRate(const State& state) const;

  /**
   * Broadcats a ROS TF transform from the input position and orientation.
   *
   * @param[in] p Position
   * @param[in] q Orientation unit quaternion.
   */
  void broadcastTf(const Vector3& p, const Quaternion& q) const;

  void publishSLAMFeatures(const State& state);

  void eigen2RosPoseCov(
      const Matrix& cov_eigen,
      geometry_msgs::msg::PoseWithCovariance::_covariance_type& cov_ros) const;
};
} // end namespace x

#endif  // NODE_H_
