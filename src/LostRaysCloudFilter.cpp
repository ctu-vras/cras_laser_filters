#include <cmath>
#include <limits>

#include <ros/ros.h>
#include <cras_laser_filters/LostRaysCloudFilter.h>
#include <cras_cpp_common/cloud.hpp>

#include <pluginlib/class_list_macros.h>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace cras_laser_filters {

bool LostRaysCloudFilter::configure() {

  this->missedRayDistance = this->getParam("missed_ray_distance", 50.0f, "m");

  if (this->getParam("regular_cloud", false))
  {
    const auto minVertAngle = this->getParam("min_vertical_angle", -1.0f, "rad");
    const auto maxVertAngle = this->getParam("max_vertical_angle", 1.0f, "rad");
    const auto minHorzAngle = this->getParam("min_horizontal_angle", 0.0f, "rad");
    const auto maxHorzAngle = this->getParam("max_horizontal_angle", 2.0f * M_PIf32, "rad");
    const auto width = this->getParam("width", 100u, "rays");
    const auto height = this->getParam("height", 32u, "rays");

    std::vector<std::vector<Eigen::Vector3f>> rayDirections;

    const auto vertStep = (maxVertAngle - minVertAngle) / (height - 1);
    const auto horzStep = (maxHorzAngle - minHorzAngle) / (width - 1);

    float vertAngle = minVertAngle;
    float horzAngle = minHorzAngle;
    rayDirections.resize(height);
    for (size_t row = 0; row < height; ++row, vertAngle = minVertAngle + row * vertStep)
    {
      rayDirections[row].resize(width);
      for (size_t col = 0; col < width; ++col, horzAngle = minHorzAngle + col * horzStep)
      {
        rayDirections[row][col].x() = std::cos(horzAngle) * std::cos(vertAngle);
        rayDirections[row][col].y() = std::sin(horzAngle) * std::cos(vertAngle);
        rayDirections[row][col].z() = std::sin(vertAngle);
      }
    }
    this->updateMissedRayEnds(this->missedRayDistance, rayDirections);
  }

  const auto rayDirectionsTopic = this->getParam("ray_directions_topic", "ray_directions");

  ros::NodeHandle nh("~");
  this->rayDirectionsSub = nh.subscribe(rayDirectionsTopic, 1, &LostRaysCloudFilter::onRayDirections, this);

  ROS_INFO_STREAM(this->getName() << ": Successfully configured.");
  return true;
}

bool LostRaysCloudFilter::update(const sensor_msgs::PointCloud2& input_scan, sensor_msgs::PointCloud2& filtered_scan) {

  const auto cloudHasDirections = cras::hasField(input_scan, "ray_dir_x") && cras::hasField(input_scan, "ray_dir_y") && cras::hasField(input_scan, "ray_dir_z");

  if (this->missedRayEnds.empty() && !cloudHasDirections)
  {
    ROS_WARN_STREAM_DELAYED_THROTTLE(1.0, this->getName() << ": missed ray directions not yet configured");
    return false;
  }

  if (input_scan.width == 0 || input_scan.height == 0)
  {
    ROS_WARN_STREAM_ONCE(this->getName() << ": Empty cloud received");
    return true;
  }

  if (cloudHasDirections)
  {
    this->onRayDirections(input_scan);
  }

  if (input_scan.height != this->missedRayEnds.size() || input_scan.width != this->missedRayEnds[0].size())
  {
    ROS_ERROR_STREAM_ONCE(this->getName() << ": Cloud dimensions (" << input_scan.width << "x" << input_scan.height <<
      ") do not match the configured filter dimensions (" << this->missedRayEnds[0].size() << "x" << this->missedRayEnds.size() << ")");
    return false;
  }

  filtered_scan = input_scan;

  sensor_msgs::PointCloud2Iterator<float> it_x(filtered_scan, "x");
  sensor_msgs::PointCloud2Iterator<float> it_y(filtered_scan, "y");
  sensor_msgs::PointCloud2Iterator<float> it_z(filtered_scan, "z");

  size_t i = 0;
  size_t numMissed = 0;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    for (size_t row = 0; row < input_scan.height; ++row)
    {
      for (size_t col = 0; col < input_scan.width; ++col)
      {
        Eigen::Vector3f v(*it_x, *it_y, *it_z);
        if (std::isfinite(v.norm()) && v.norm() <= this->missedRayDistance)
        {
          *it_x = *it_y = *it_z = std::numeric_limits<float>::infinity();
        }
        else
        {
          *it_x = this->missedRayEnds[row][col].x();
          *it_y = this->missedRayEnds[row][col].y();
          *it_z = this->missedRayEnds[row][col].z();
          ++numMissed;
        }
        ++i; ++it_x; ++it_y; ++it_z;
      }
    }
  }

  if (numMissed > 0)
    ROS_INFO_STREAM("Num missed " << numMissed);

  return true;
}

void LostRaysCloudFilter::updateMissedRayEnds(
  const float distance, const std::vector<std::vector<Eigen::Vector3f>>& rayDirections)
{
  std::lock_guard<std::mutex> lock(this->mutex);

  this->missedRayEnds = rayDirections;  // copy the structure
  for (size_t row = 0; row < rayDirections.size(); ++row)
  {
    for (size_t col = 0; col < rayDirections[row].size(); ++col)
    {
      this->missedRayEnds[row][col] = this->missedRayEnds[row][col].normalized() * distance;
    }
  }
}

void LostRaysCloudFilter::onRayDirections(const sensor_msgs::PointCloud2& msg)
{
  if (!cras::hasField(msg, "ray_dir_x") || !cras::hasField(msg, "ray_dir_y") || !cras::hasField(msg, "ray_dir_z"))
  {
    ROS_ERROR_STREAM(this->getName() << ": Ray directions cloud doesn't contain fields ray_dir_x, ray_dir_y, ray_dir_z");
    return;
  }

  sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "ray_dir_x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "ray_dir_y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "ray_dir_z");

  size_t i = 0;
  std::vector<std::vector<Eigen::Vector3f>> rayDirections;

  rayDirections.resize(msg.height);

  for (size_t row = 0; row < msg.height; ++row)
  {
    rayDirections[row].resize(msg.width);
    for (size_t col = 0; col < msg.width; ++col)
    {
      rayDirections[row][col].x() = *it_x;
      rayDirections[row][col].y() = *it_y;
      rayDirections[row][col].z() = *it_z;
      ++i; ++it_x; ++it_y; ++it_z;
    }
  }

  this->updateMissedRayEnds(this->missedRayDistance, rayDirections);
}

}

PLUGINLIB_EXPORT_CLASS(cras_laser_filters::LostRaysCloudFilter, filters::FilterBase<sensor_msgs::PointCloud2>);
