// Author: 澜汐善溟渊(Hafilsave)
#pragma once
// act::PointCloud (POD) <-> pcl::PointCloud<pcl::PointXYZ> 双向转换。
// 使用本头文件即引入 PCL 依赖，仅在确实需要 PCL 生态时 include。
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <act_camera/point_types.hpp>

namespace cvp
{
    // POD 点云 -> PCL 点云（拷贝，返回共享指针）
    inline pcl::PointCloud<pcl::PointXYZ>::Ptr to_pcl(const act::PointCloud& points)
    {
        auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        cloud->points.reserve(points.size());
        for (const auto& p : points)
        {
            cloud->points.emplace_back(static_cast<float>(p.x),
                                       static_cast<float>(p.y),
                                       static_cast<float>(p.z));
        }
        cloud->width = static_cast<pcl::PointCloud<pcl::PointXYZ>::DepthType>(cloud->points.size());
        cloud->height = 1;
        cloud->is_dense = false;
        cloud->sensor_origin_ = {0, 0, 0, 1};
        return cloud;
    }

    // PCL 点云 -> POD 点云（拷贝）
    inline act::PointCloud from_pcl(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud)
    {
        act::PointCloud points;
        if (!cloud)
        {
            return points;
        }
        points.reserve(cloud->points.size());
        for (const auto& p : cloud->points)
        {
            points.emplace_back();
            points.back().x = p.x;
            points.back().y = p.y;
            points.back().z = p.z;
        }
        return points;
    }
} // namespace cvp
