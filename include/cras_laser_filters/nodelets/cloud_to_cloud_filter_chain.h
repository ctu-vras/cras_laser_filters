#pragma once

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <cras_cpp_common/filter_utils.hpp>
#include <cras_cpp_common/nodelet_utils.hpp>

#include <cras_cpp_common/filter_chain_nodelet.hpp>

namespace cras_laser_filters {
/*
 * \brief Laser filtering's task is to alter the raw laser scans to increase their usability.
 */
class CloudToCloudFilterChain : public cras::FilterChainNodelet<sensor_msgs::PointCloud2> {

public:
  //! Read ROS parameters, initialize publishers/subscribers, initialize other class members. ROS::init() is assumed to have been called before.
  CloudToCloudFilterChain();

  ~CloudToCloudFilterChain() override = default;
};
}
