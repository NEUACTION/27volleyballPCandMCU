// Author: 澜汐善溟渊(Hafilsave)
#pragma once
// act_camera 的轻量点云类型 —— 零依赖（不需要 PCL / Eigen），
// 供不使用 PCL 的下游快速使用。需要 PCL 生态请配合 cv_pcl 包的转换接口。
#include <vector>

namespace act
{
    struct PointXYZ
    {
        float x = 0.f;
        float y = 0.f;
        float z = 0.f;
    };

    using PointCloud = std::vector<PointXYZ>;
} // namespace act
