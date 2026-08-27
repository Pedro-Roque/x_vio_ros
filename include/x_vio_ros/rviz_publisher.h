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

#ifndef RVIZPUBLISHER_H_
#define RVIZPUBLISHER_H_

#include "x/vio/types.h"

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

#define OPP_LIFETIME 1
#define OPP_SCALE 0.02
#define PER_SCALE 0.06

class rvizPublisher {
 public:
  explicit rvizPublisher(rclcpp::Node* node)
      : node_(node),
        trail_counter(0) {}

  void setUpPublishers(const int n_poses_max, const int n_slam_features_max) {
    marker_opp_in_pub_ =
      node_->create_publisher<visualization_msgs::msg::Marker>("opportunistic_inliers", n_poses_max);
    marker_opp_out_pub_ =
      node_->create_publisher<visualization_msgs::msg::Marker>("opportunistic_outliers", n_poses_max);
    marker_per_pub_ =
      node_->create_publisher<visualization_msgs::msg::Marker>("persistent_features", n_slam_features_max);
  }

  void publishMsckfFeatures(const x::Vector3dArray& inliers,
		  	      const x::Vector3dArray& outliers)
  {
    // Inliers
    for(size_t i=0; i < inliers.size(); i++)
    {
      const Eigen::Vector3d& feature(inliers[i]);
      publish3dFeature(feature[0],
		       feature[1],
		       feature[2],
		       0,
		       false);
    }
    
    // Outliers
    for(size_t j=0; j < outliers.size(); j++)
    {
      const Eigen::Vector3d& feature(outliers[j]);
      publish3dFeature(feature[0],
		       feature[1],
		       feature[2],
		       0,
		       true);
    }
  }

  void publish3dFeature(const double x,
                        const double y,
                        const double z,
                        const double id,
                        const int outlier)
  {
    // Visual marker initialization
    visualization_msgs::msg::Marker point;
    point.header.frame_id = "world";
    point.header.stamp    = node_->now();
    point.ns = "msckf_features";
    point.id              = trail_counter;
    point.type            = visualization_msgs::msg::Marker::CUBE;
    point.action          = visualization_msgs::msg::Marker::ADD;
    point.lifetime        = rclcpp::Duration::from_seconds(OPP_LIFETIME);
    point.scale.x         = OPP_SCALE;
    point.scale.y         = OPP_SCALE;
    point.scale.z         = OPP_SCALE;
    point.pose.position.x = x;
    point.pose.position.y = y;
    point.pose.position.z = z;
    point.pose.orientation.x = 0.0;
    point.pose.orientation.y = 0.0;
    point.pose.orientation.z = 0.0;
    point.pose.orientation.w = 1.0;

    if (outlier)
    {
      // Opportunistic outliers are black
      point.color.r = 0.0;
      point.color.g = 0.0;
      point.color.b = 0.0;
      point.color.a = 1.0;

      marker_opp_out_pub_->publish(point);
    }
    else
    {
      // Opportunistic inliers are orange
      point.color.r = 200.0 / 255.0;
      point.color.g = 140.0 / 255.0;
      point.color.b = 45.0 / 255.0;
      point.color.a = 1.0f;

      marker_opp_in_pub_->publish(point);
    }

    trail_counter++;
  }

  // Delete all persistent features printed in rviz
  void deleteAllPersistentFeatures()
  {
    visualization_msgs::msg::Marker del_msg;
    del_msg.header.frame_id = "world";
    del_msg.header.stamp = node_->now();
    del_msg.action = visualization_msgs::msg::Marker::DELETEALL;

    marker_per_pub_->publish(del_msg);
  }

  void publishPersistentFeature(double const x,
                                double const y,
                                double const z,
                                double const id)
  {
    visualization_msgs::msg::Marker point;

    point.header.frame_id = "world";
    point.header.stamp = node_->now();
    point.action = visualization_msgs::msg::Marker::ADD;
    point.lifetime = rclcpp::Duration(0, 0);
    point.ns = "slam_features";
    point.id = static_cast<int>(id);
    point.type = visualization_msgs::msg::Marker::CUBE;

    point.scale.x = PER_SCALE;
    point.scale.y = PER_SCALE;
    point.scale.z = PER_SCALE;

    // Make persistent point green
    point.color.r = 50.0 / 255.0;
    point.color.g = 1.0 / 2.0;
    point.color.b = 50.0 / 255.0;
    point.color.a = 1.0f;

    point.pose.position.x = x;
    point.pose.position.y = y;
    point.pose.position.z = z;
    point.pose.orientation.x = 0.0;
    point.pose.orientation.y = 0.0;
    point.pose.orientation.z = 0.0;
    point.pose.orientation.w = 1.0;

    marker_per_pub_->publish(point);
  }

 private:
  rclcpp::Node* node_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_opp_in_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_opp_out_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_per_pub_;

  unsigned int trail_counter;

};  // End of class rvizPublisher

#endif
