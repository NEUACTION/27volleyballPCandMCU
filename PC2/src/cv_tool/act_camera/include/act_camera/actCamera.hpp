// Author: 澜汐善溟渊(Hafilsave)
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/opencv.hpp>
#include "act_camera/point_types.hpp"

namespace act
{
    // 数据流
    enum class Stream
    {
        COLOR,   // 彩色图（BGR）
        DEPTH,   // 深度图（Z16 / 16UC1）
    };

    // 相机类型
    enum class CameraType
    {
        USB,        // USB 相机（V4L2）
        REALSENSE,  // RealSense 深度相机
    };

    // 相机抽象基类：所有相机的通用契约
    //   - stream_update : 取一路数据（必须实现，不支持的流返回 false）
    //   - update        : 兼容旧接口，取 COLOR 流（默认实现）
    //   - cloud         : 深度图 → 点云（深度相机实现，其他默认 false）
    //   - Release       : 释放资源（有硬件的必须实现，默认空操作）
    class Camera
    {
    public:
        virtual bool stream_update(Stream s, cv::Mat& out) = 0;

        // 兼容旧调用：取 COLOR 流，返回时间戳（0 表示失败）
        virtual uint64_t update(cv::Mat& out)
        {
            if (stream_update(Stream::COLOR, out))
            {
                return static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::system_clock::now().time_since_epoch()).count());
            }
            return 0;
        }

        // 融合版点云接口：roi_mask 优先（逐非零像素），其次 roi（按 gap 采样），都无则全图采样
        virtual bool cloud(const cv::Mat& depth,
                           PointCloud& points,
                           const cv::Mat& roi_mask = cv::Mat(),
                           cv::Rect roi = cv::Rect())
        {
            (void)depth; (void)points; (void)roi_mask; (void)roi;
            return false;
        }

        virtual void Release() {}
        virtual ~Camera() = default;
    };

    // 前置声明（完整定义见各自头文件，工厂函数在 actCamera.cpp 里实现，避免循环包含）
    class USBCamera;
    class RealsenseCamera;

    // ==================== 统一入口 ====================
    class ActCamera
    {
    public:
        // 例：ActCamera cam{"/path/config.yaml", act::CameraType::USB};
        ActCamera(const std::string& config_path, CameraType type)
            : type_(type)
        {
            camera_ = create_camera_(type, config_path);
        }

        // 显式析构：走 Release，保证硬件资源一定释放
        ~ActCamera() { Release(); }

        ActCamera(const ActCamera&) = delete;
        ActCamera& operator=(const ActCamera&) = delete;

        // 手动释放（幂等，可重复调用）；释放后其余方法返回 false
        void Release()
        {
            if (camera_)
            {
                camera_->Release();
                camera_.reset();
            }
        }
        bool released() const { return !camera_; }

        bool stream_update(Stream s, cv::Mat& out)
        {
            return camera_ && camera_->stream_update(s, out);
        }
        // 兼容旧写法：COLOR 流 + 时间戳（0 = 失败）
        uint64_t update(cv::Mat& img)
        {
            if (!camera_) return 0;
            return camera_->update(img);
        }

        bool cloud(const cv::Mat& depth, PointCloud& points,
                   const cv::Mat& roi_mask = cv::Mat(), cv::Rect roi = cv::Rect())
        {
            return camera_ && camera_->cloud(depth, points, roi_mask, roi);
        }

        // 向下转型：访问某相机的专属接口（如 RealsenseCamera::Color_rect2Depth_rect）
        // 类型不匹配时返回 nullptr（不会崩溃），记得判空
        template <class T>
        T* as() { return dynamic_cast<T*>(camera_.get()); }

        CameraType type() const { return type_; }

    private:
        static std::unique_ptr<Camera> create_camera_(CameraType type, const std::string& cfg);
        std::unique_ptr<Camera> camera_;
        CameraType type_;
    };

} // namespace act
