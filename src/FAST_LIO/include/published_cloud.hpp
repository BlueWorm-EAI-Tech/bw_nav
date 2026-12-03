#pragma once

#include <cmath>
#include <stdexcept>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>

namespace fast_lio
{
struct PublishedHeightFilter
{
    bool enabled = false;
    double min_z = -0.6;
    double max_z = 2.5;
};

struct PublishedSelfFilter
{
    bool enabled = false;
    double min_x = -0.50, max_x = 0.17;
    double min_y = -0.35, max_y = 0.35;
    double min_z = -0.25, max_z = 0.25;
};

inline void validatePublishedSelfFilter(const PublishedSelfFilter& filter)
{
    const double lower[] = {filter.min_x, filter.min_y, filter.min_z};
    const double upper[] = {filter.max_x, filter.max_y, filter.max_z};
    for (int axis = 0; axis < 3; ++axis)
        if (!std::isfinite(lower[axis]) || !std::isfinite(upper[axis]) ||
            lower[axis] >= upper[axis])
            throw std::invalid_argument(
                "publish.self_filter bounds must be finite and min < max");
}

inline bool insideRobot(const Eigen::Vector3d& body, const PublishedSelfFilter& filter)
{
    const Eigen::Vector3f p = body.cast<float>();
    return filter.enabled &&
        p.x() >= static_cast<float>(filter.min_x) &&
        p.x() <= static_cast<float>(filter.max_x) &&
        p.y() >= static_cast<float>(filter.min_y) &&
        p.y() <= static_cast<float>(filter.max_y) &&
        p.z() >= static_cast<float>(filter.min_z) &&
        p.z() <= static_cast<float>(filter.max_z);
}

// Keep LiDAR coordinates and every point field (including per-point time).
// Select using the body extrinsic; this cloud can feed FAST-LIO's estimator.
template<typename PointT>
std::size_t removeRobotReturns(
    pcl::PointCloud<PointT>& lidar_cloud, const Eigen::Affine3d& lidar_to_body,
    const PublishedSelfFilter& filter)
{
    if (!filter.enabled) return 0;
    std::size_t kept = 0;
    const std::size_t original_size = lidar_cloud.size();
    for (std::size_t i = 0; i < original_size; ++i)
    {
        const auto& point = lidar_cloud.points[i];
        const Eigen::Vector3d body = lidar_to_body *
            Eigen::Vector3d(point.x, point.y, point.z);
        if (!body.allFinite() || insideRobot(body, filter)) continue;
        if (kept != i) lidar_cloud.points[kept] = point;
        ++kept;
    }
    lidar_cloud.resize(kept);
    return original_size - kept;
}

// Select in IMU/body coordinates before transforming to the output frame.
// The estimator's input and internal map are never modified here.
template<typename PointT>
typename pcl::PointCloud<PointT>::Ptr makePublishedCloud(
    const pcl::PointCloud<PointT>& lidar_cloud,
    const Eigen::Affine3d& lidar_to_body,
    const PublishedHeightFilter& filter,
    const Eigen::Affine3d& body_to_output = Eigen::Affine3d::Identity(),
    const PublishedSelfFilter& self_filter = {})
{
    typename pcl::PointCloud<PointT>::Ptr output(new pcl::PointCloud<PointT>());
    output->header = lidar_cloud.header;
    output->reserve(lidar_cloud.size());
    for (const auto& point : lidar_cloud)
    {
        const Eigen::Vector3d body = lidar_to_body *
            Eigen::Vector3d(point.x, point.y, point.z);
        if (!body.allFinite()) continue;
        // Compare at the precision of the PointCloud2 coordinates so that
        // points exactly on a float32 boundary are retained.
        const float body_z = static_cast<float>(body.z());
        if (filter.enabled &&
            (body_z < static_cast<float>(filter.min_z) ||
             body_z > static_cast<float>(filter.max_z))) continue;
        if (insideRobot(body, self_filter)) continue;
        const Eigen::Vector3d position = body_to_output * body;
        PointT selected = point;
        selected.x = position.x();
        selected.y = position.y();
        selected.z = position.z();
        output->push_back(selected);
    }
    output->is_dense = true;
    return output;
}
}  // namespace fast_lio
