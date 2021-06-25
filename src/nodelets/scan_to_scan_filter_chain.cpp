#include <cras_laser_filters/nodelets/scan_to_scan_filter_chain.h>

#include <pluginlib/class_list_macros.h>

namespace cras_laser_filters {

ScanToScanFilterChain::ScanToScanFilterChain() :
    FilterChainNodelet("sensor_msgs::LaserScan", "scan", "scan_filtered", "scan_filter_chain") {
}

}

PLUGINLIB_EXPORT_CLASS(cras_laser_filters::ScanToScanFilterChain, nodelet::Nodelet) // NOLINT(cert-err58-cpp)