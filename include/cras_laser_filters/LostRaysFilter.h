#pragma once

#include <cras_cpp_common/filter_utils/filter_base.hpp>
#include <sensor_msgs/LaserScan.h>

namespace cras_laser_filters {

class LostRaysFilter : public cras::FilterBase<sensor_msgs::LaserScan> {
  public:
  ~LostRaysFilter() override = default;

  //! Read config parameters loaded by FilterBase::configure(string, NodeHandle)
  bool configure() override;

  //! Apply the filter.
  bool update(const sensor_msgs::LaserScan& input_scan, sensor_msgs::LaserScan& filtered_scan) override;
};

}
