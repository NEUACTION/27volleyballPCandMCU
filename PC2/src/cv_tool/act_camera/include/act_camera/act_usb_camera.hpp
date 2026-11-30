// Author: 澜汐善溟渊(Hafilsave)
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>  
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <functional>
#include <fstream>
#include <glob.h>
#include <iostream>
#include <linux/videodev2.h>
#include <memory>
#include <opencv2/opencv.hpp>
#include <queue>
#include <sstream>
#include <string_view>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>

#include "record_and_buffer/buffer.hpp"
#include "act_camera/actCamera.hpp"

namespace act
{
    template <typename T>
    class DelayBuffer
    {
    public:
        DelayBuffer(size_t num, T default_val = T()) : delay_num_(num), default_val_(default_val)
        {
            for(size_t i = 0; i < num; i++)
            {
                buffer_.push(default_val_);
            }
        }
        T process(T data)
        {
            buffer_.push(data);
            T result = buffer_.front();
            buffer_.pop();
            return result;
        }
    
    private:
        std::queue<T> buffer_;
        size_t delay_num_;
        T default_val_;
    };
    
    class USBCamera : public Camera
    {
    public:
        USBCamera(const std::string& config_path);
        ~USBCamera() = default;
    
        USBCamera(const USBCamera&) = delete;
        USBCamera& operator=(const USBCamera&) = delete;
        USBCamera(USBCamera&&) = delete;
        USBCamera& operator=(USBCamera&&) = delete;
    
        uint64_t update (cv::Mat& frame) override;
        bool stream_update(Stream s, cv::Mat& out) override;
        void Release() override;
    private:
        void set_cam_();
        void Init_();
        void findCameras_();
        std::string trimLeading_(const std::string& s);
        std::string extractInfo_(const std::string& cmd);
        std::string extractFieldFromInfo_(const std::string& info, const std::string& field);
        bool reconnect_();

        cv::VideoCapture cap_;
        std::string camera_string_;
        int camera_id_;
        uint64_t timestamp_;
        DelayBuffer<uint64_t> timestamp_delay_;
        int consecutive_failures_;
        int max_failures_;
        
        // 相机参数
        std::string path_;
        std::string camera_type_;
        int width_;
        int height_;
        int fps_; // 帧率
        int exposure_; // 曝光时间
        int gain_; // 增益
        int wb_temperature_; // 白平衡温度
        bool if_camera_ = true; // true=连接实时相机, false=回放 video_path_ 指定的视频文件（仿照 RealsenseCamera::if_camera_）
        std::string video_path_; // if_camera_=false 时使用的视频文件路径
    };
} // namespace act
