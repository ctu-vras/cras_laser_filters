#pragma once

#include <mutex>
#include <vector>
#include <Eigen/Core>

#include <cras_cpp_common/filter_utils/filter_base.hpp>
#include <sensor_msgs/PointCloud2.h>

namespace cras_laser_filters {

class LostRaysCloudFilter : public cras::FilterBase<sensor_msgs::PointCloud2> {
  public:
  ~LostRaysCloudFilter() override = default;

  //! Read config parameters loaded by FilterBase::configure(string, NodeHandle)
  bool configure() override;

  //! Apply the filter.
  bool update(const sensor_msgs::PointCloud2& input_scan, sensor_msgs::PointCloud2& filtered_scan) override;

protected:
  float missedRayDistance {0.0};
  std::vector<std::vector<Eigen::Vector3f>> missedRayEnds;

  void updateMissedRayEnds(float distance, const std::vector<std::vector<Eigen::Vector3f>>& rayDirections);

  void onRayDirections(const sensor_msgs::PointCloud2& msg);

  ros::Subscriber rayDirectionsSub;

  std::mutex mutex;
};

}
