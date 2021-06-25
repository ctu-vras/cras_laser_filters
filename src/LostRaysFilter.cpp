#include <cmath>

#include <cras_laser_filters/LostRaysFilter.h>

#include <pluginlib/class_list_macros.h>

namespace cras_laser_filters {

bool LostRaysFilter::configure() {
  ROS_INFO_STREAM(this->getName() << ": Successfully configured.");
  return true;
}

bool LostRaysFilter::update(const sensor_msgs::LaserScan &input_scan, sensor_msgs::LaserScan &filtered_scan) {
  filtered_scan = input_scan;
  filtered_scan.range_min = filtered_scan.range_max - 0.001f;
  filtered_scan.range_max += 1.0f;

  for (auto& range : filtered_scan.ranges) {
    if (!std::isfinite(range))
      range = input_scan.range_max;
  }

  return true;
}

}

PLUGINLIB_EXPORT_CLASS(cras_laser_filters::LostRaysFilter, filters::FilterBase<sensor_msgs::LaserScan>);
