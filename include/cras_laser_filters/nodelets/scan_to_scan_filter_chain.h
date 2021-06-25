#pragma once

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>

#include <cras_cpp_common/filter_utils.hpp>
#include <cras_cpp_common/nodelet_utils.hpp>

#include <cras_cpp_common/filter_chain_nodelet.hpp>

namespace cras_laser_filters {
/*
 * \brief Laser filtering's task is to alter the raw laser scans to increase their usability.
 */
class ScanToScanFilterChain : public cras::FilterChainNodelet<sensor_msgs::LaserScan> {

public:
  //! Read ROS parameters, initialize publishers/subscribers, initialize other class members. ROS::init() is assumed to have been called before.
  ScanToScanFilterChain();

  ~ScanToScanFilterChain() override = default;
};
}
