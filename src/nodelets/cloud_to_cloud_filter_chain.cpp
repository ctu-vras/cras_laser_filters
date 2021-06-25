#include <cras_laser_filters/nodelets/cloud_to_cloud_filter_chain.h>

#include <pluginlib/class_list_macros.h>

namespace cras_laser_filters {

CloudToCloudFilterChain::CloudToCloudFilterChain() :
  FilterChainNodelet("sensor_msgs::PointCloud2", "cloud_in", "cloud_filtered", "cloud_filter_chain") {
}

}

PLUGINLIB_EXPORT_CLASS(cras_laser_filters::CloudToCloudFilterChain, nodelet::Nodelet) // NOLINT(cert-err58-cpp)