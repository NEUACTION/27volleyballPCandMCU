// Author: 澜汐善溟渊(Hafilsave)
#pragma once

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

#include <librealsense2/rs.hpp>
#include <librealsense2/rs_advanced_mode.hpp>
#include <librealsense2/rsutil.h>
#include <opencv2/opencv.hpp>
#include "act_camera/point_types.hpp"
#include "act_camera/actCamera.hpp"
#include "record_and_buffer/buffer.hpp"

namespace act
{
    class RealsenseCamera : public Camera
    {
    public:
        RealsenseCamera(const std::string& config_path);
        RealsenseCamera(const RealsenseCamera&) = delete;
        RealsenseCamera& operator=(const RealsenseCamera&) = delete;
        ~RealsenseCamera()
        {
            Release();
        }

        // ===== 统一接口 =====
        bool stream_update(Stream s, cv::Mat& out) override;
        uint64_t update(cv::Mat& frame) override;   // COLOR 流 + 时间戳
        void Release() override;
        // 统一接口的点云能力：roi_mask 优先，其次 roi，都无则按 gap 全图采样
        bool cloud(const cv::Mat& depth, PointCloud& points, const cv::Mat& roi_mask = cv::Mat(), cv::Rect roi = cv::Rect()) override;

        // ===== Realsense 专属接口 =====
        uint64_t Update_color(cv::Mat& color);
        uint64_t Update_depth(cv::Mat& depth);
        cv::Rect Color_rect2Depth_rect(const cv::Rect& color_rect, const cv::Mat& depth);
        // 兼容旧接口
        PointCloud Get_pointcloud(const cv::Mat& depth, const cv::Mat& mask);
        PointCloud Get_pointcloud(const cv::Mat& depth, const cv::Rect& roi);


        rs2_intrinsics Get_depth_intrin() { return depth_intrin_; }
        rs2_intrinsics Get_color_intrin() { return color_intrin_; }
        rs2_extrinsics Get_depth2color() { return depth2color_; }
        rs2_extrinsics Get_color2depth() { return color2depth_; }

    private:
        // 相机自己读取的参数
        rs2::context ctx_; // 管理所有设备，枚举相机，访问设备列表
        rs2::device_hub device_hub_; // 检测相机连接状态
        rs2::device device_; // 当前正在使用的设备
        size_t device_count_; // 当前设备的数量
        rs2_intrinsics depth_intrin_; // 深度相机内参
        rs2_intrinsics color_intrin_;
        rs2_extrinsics depth2color_; // 颜色相机到深度相机的外参
        rs2_extrinsics color2depth_;
        rs2::pipeline depth_pipe_; // 深度相机管道，启动流，后台取帧
        rs2::pipeline color_pipe_; // 颜色相机管道，启动流，后台取帧
        rs2::config depth_cfg_; // 深度相机配置，分辨率，帧率，格式，绑定设备
        rs2::config color_cfg_; // 颜色相机配置
        rs2::frameset depth_frameset_; // 一次wait_for_frames()拿到帧集合
        rs2::frameset color_frameset_; // 一次wait_for_frames()拿到帧集合
        std::mutex depth_mutex_; // 深度相机数据互斥
        std::mutex color_mutex_; // 颜色相机数据互斥
        int gap_val_width_; // 点云生成时宽度方向的间隔
        int gap_val_height_; // 点云生成时高度方向的间隔
        bool pipeline_color_started_; // 颜色相机管道是否启动
        bool pipeline_depth_started_; // 深度相机管道是否启动

        // 其他参数
        bool if_camera_;
        std::string serial_; // 当前设备的序列号
        int restart_count_ = 3; // 断连后最大重连尝试次数
        bool wait_for_device_ = true; // 初始化时是否无限等待设备接入
        int cloud_generate_threshold_; // 点云生成阈值
        float cloud_depth_max_; // 点云生成最大深度
        int depth_width_; // 深度相机宽度
        int depth_height_; // 深度相机高度
        int depth_frame_rate_; // 深度相机帧率
        int color_width_; // 颜色相机宽度
        int color_height_; // 颜色相机高度
        int color_frame_rate_; // 颜色相机帧率
        bool if_record_; // 是否录制
        std::string bag_path_; // 录制路径
        std::string json_path_; // json文件路径
        std::ifstream json_file_; // json文件读取
        std::string json_str_; // json文件字符串
        bool json_loaded_; // json文件是否已加载
        int ts_warmup_;
        int ts_avg_n_;

        cv::Mat color_img_; // 颜色图像
        cv::Mat depth_img_; // 深度图像
        cv::Mat depth_cloud_; // 深度点云

        struct TsState
        {
            int count = 0;        // 已收帧数（含 warmup 内）
            long long offset_sum = 0;   // 已累加的 (now_ms - sensor_ms) 之和
            long long offset = 0;   // 偏移量
        };
        TsState ts_color_;
        TsState ts_depth_;
        bool depth_time_warning_ = false;
        std::chrono::steady_clock::time_point depth_global_started_{};
        unsigned depth_time_diag_count_ = 0;

        uint64_t stabilize(TsState& st, long long sensor_ms);

        void init_camera_();
        bool find_device_(std::string& serial);
        bool is_connected_() const;
        bool try_reconnect_();
        void stop_pipelines_();
        void handle_disconnect_();
        void pointcloud_(PointCloud& cloud, const cv::Mat& depth, const cv::Mat& mask, const cv::Rect& roi, bool full);
        inline void try_add_point_(PointCloud& cloud, int x, int y, const cv::Mat& depth);
    };
} // namespace act
