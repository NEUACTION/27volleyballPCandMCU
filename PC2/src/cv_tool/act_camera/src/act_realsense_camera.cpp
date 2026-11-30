// Author: 澜汐善溟渊(Hafilsave)
#include "act_camera/act_realsense_camera.hpp"

#include <dirent.h>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <signal.h>
#include <string>

namespace act
{
    RealsenseCamera::RealsenseCamera(const std::string &config_path)
        : device_hub_(ctx_)
    {
        cv::FileStorage fs(config_path, cv::FileStorage::READ);
        if (!fs.isOpened())
        {
            std::cerr << "Error: Failed to open config file: " << config_path << std::endl;
            return;
        }
    
        fs["ifcamera"] >> if_camera_;
        fs["cloud_generate_threshould"] >> cloud_generate_threshold_;
        fs["cloud_depth_max"] >> cloud_depth_max_;
        fs["depth_width"] >> depth_width_;
        fs["depth_height"] >> depth_height_;
        fs["depth_frame_rate"] >> depth_frame_rate_;
        fs["color_width"] >> color_width_;
        fs["color_height"] >> color_height_;
        fs["color_frame_rate"] >> color_frame_rate_;
        fs["ifrecord"] >> if_record_;
        fs["bag_path"] >> bag_path_;
        fs["json_path"] >> json_path_;
        fs["ts_warmup"] >> ts_warmup_;
        fs["ts_avg_n"] >> ts_avg_n_;

        fs["pipeline_color_started"] >> pipeline_color_started_;
        fs["pipeline_depth_started"] >> pipeline_depth_started_;
        if (!fs["restart_count"].empty())
        {
            fs["restart_count"] >> restart_count_;
        }
        
        fs.release();
    
        if(!pipeline_depth_started_ && !pipeline_color_started_)
        {
            throw std::runtime_error("深度相机至少启动一个管道");
        }
    
        // 加载json文件
        if(!json_path_.empty())
        {
            json_file_.open(json_path_);
            if(!json_file_.is_open())
            {
                std::cerr << "Error: Failed to open json file: " << json_path_ << std::endl;
                return;
            }
            if(json_file_.good())
            {
                json_str_ = std::string((std::istreambuf_iterator<char>(json_file_)), std::istreambuf_iterator<char>());
                json_loaded_ = true;
                std::cout << "Json file loaded successfully." << std::endl;
            }
            json_file_.close();
        }
    
        color_img_.create(color_height_, color_width_, CV_8UC3);
        if(pipeline_depth_started_)
        {
            depth_img_.create(depth_height_, depth_width_, CV_16UC1);
            depth_cloud_.create(depth_height_, depth_width_, CV_16UC1);
            gap_val_width_ = static_cast<int>(depth_width_ / cloud_generate_threshold_ + 1);
            gap_val_height_ = static_cast<int>(depth_height_ / cloud_generate_threshold_ + 1);
        }
    
        init_camera_();
    }
    
    void RealsenseCamera::init_camera_()
    {
        // 拿内外参
        rs2::pipeline tmp_pipe;
        rs2::config tmp_cfg;
        if (!if_camera_)
        {
            tmp_cfg.enable_device_from_file(bag_path_);
        }
        else
        {
            {
                const char* markers[2] = {"usbfs", "video"};
                std::vector<pid_t> victims;
                DIR* proc = opendir("/proc");
                if (proc)
                {
                    struct dirent* pd;
                    while ((pd = readdir(proc)) != nullptr)
                    {
                        char* ep;
                        pid_t pid = static_cast<pid_t>(strtol(pd->d_name, &ep, 10));
                        if (*ep != '\0' || pid <= 0)
                        {
                            continue;
                        }
                        pid_t ppid = 0;
                        {
                            std::ifstream pstat(std::string("/proc/") + pd->d_name + "/stat");
                            std::string line;
                            if (pstat && std::getline(pstat, line))
                            {
                                size_t pos = line.rfind(')');
                                if (pos != std::string::npos)
                                {
                                    std::istringstream rest(line.substr(pos + 1));
                                    int state;
                                    rest >> state >> ppid;
                                }
                            }
                        }
                        if (ppid == 0 || ppid == 1)
                        {
                            continue;
                        }
                        char fds_path[256];
                        snprintf(fds_path, sizeof(fds_path), "/proc/%d/fd", pid);
                        DIR* fds = opendir(fds_path);
                        if (!fds)
                        {
                            continue;
                        }
                        bool hit = false;
                        struct dirent* fd;
                        while (!hit && (fd = readdir(fds)) != nullptr)
                        {
                            if (strncmp(fd->d_name, ".", 1) == 0)
                            {
                                continue;
                            }
                            char link_path[512] = {0};
                            char target[1024] = {0};
                            snprintf(link_path, sizeof(link_path), "/proc/%d/fd/%s", pid, fd->d_name);
                            ssize_t n = readlink(link_path, target, sizeof(target) - 1);
                            if (n > 0)
                            {
                                for (int i = 0; i < 2; i++)
                                {
                                    if (strstr(target, markers[i]) != nullptr)
                                    {
                                        hit = true;
                                        break;
                                    }
                                }
                            }
                        }
                        closedir(fds);
                        if (hit)
                        {
                            victims.push_back(pid);
                        }
                    }
                    closedir(proc);
                }
                for (pid_t pid : victims)
                {
                    char proc[64];
                    snprintf(proc, sizeof(proc), "/proc/%d/comm", pid);
                    std::string comm;
                    std::ifstream cf(proc);
                    if (cf)
                    {
                        std::getline(cf, comm);
                    }
                    std::cerr << "camera busy: 杀掉占用进程 PID=" << pid
                              << " (" << (comm.empty() ? "?" : comm) << ")" << std::endl;
                    kill(pid, SIGKILL);
                }
                if (!victims.empty())
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                }
            }

            if (!find_device_(serial_))
            {
                throw std::runtime_error("未检测到 RealSense 相机，初始化失败");
            }
            tmp_cfg.enable_device(serial_);
        }
        tmp_cfg.enable_stream(RS2_STREAM_DEPTH, depth_width_, depth_height_, RS2_FORMAT_Z16, depth_frame_rate_);
        tmp_cfg.enable_stream(RS2_STREAM_COLOR, color_width_, color_height_, RS2_FORMAT_BGR8, color_frame_rate_);
        auto tmp_selection = tmp_pipe.start(tmp_cfg);
        auto tmp_depth = tmp_selection.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
        auto tmp_color = tmp_selection.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
        depth_intrin_ = tmp_depth.get_intrinsics();
        color_intrin_ = tmp_color.get_intrinsics();
        depth2color_  = tmp_depth.get_extrinsics_to(tmp_color);
        color2depth_  = tmp_color.get_extrinsics_to(tmp_depth);
        tmp_pipe.stop();
    
        // 初始化管道
        if (!if_camera_)
        {
            if(pipeline_color_started_)
            {
                color_cfg_.enable_device_from_file(bag_path_);
            }
            if(pipeline_depth_started_)
            {
                depth_cfg_.enable_device_from_file(bag_path_);
            }
        }
        else
        {
            if (!find_device_(serial_))
            {
                throw std::runtime_error("未检测到 RealSense 相机，初始化失败");
            }
            if(pipeline_depth_started_)
            {
                depth_cfg_.enable_device(serial_);
            }
            if(pipeline_color_started_)
            {
                color_cfg_.enable_device(serial_);
            }
        }
        if(pipeline_depth_started_)
        {
            depth_cfg_.enable_stream(RS2_STREAM_DEPTH, depth_width_, depth_height_, RS2_FORMAT_Z16, depth_frame_rate_);
        }
        if(pipeline_color_started_)
        {
            color_cfg_.enable_stream(RS2_STREAM_COLOR, color_width_, color_height_, RS2_FORMAT_BGR8, color_frame_rate_);
        }
        std::cout << "enable stream Ok .." << std::endl;
    
        rs2::pipeline_profile depth_selection, color_selection;
        if(pipeline_depth_started_)
        {
            depth_selection = depth_pipe_.start(depth_cfg_);
            device_ = depth_selection.get_device();
        }
        if(pipeline_color_started_)
        {
            color_selection = color_pipe_.start(color_cfg_);
            if(!device_)
            {
                device_ = color_selection.get_device();
            }
        }
    
        if(if_camera_ && pipeline_depth_started_ && json_loaded_ && !json_str_.empty())
        {
            auto depth_dev = depth_selection.get_device();
            auto serializable = depth_dev.as<rs2::serializable_device>();
            try
            {
                serializable.load_json(json_str_);
            }
            catch (const rs2::error& e)
            {
                std::cerr << "Failed to load JSON configuration: " << e.what() << std::endl;
            }
        }
    
        // Enable SDK device-clock -> Unix/system-clock mapping after JSON
        // configuration, which may change sensor options. Reapplied on reconnect.
        depth_time_warning_ = false;
        depth_time_diag_count_ = 0;
        depth_global_started_ = std::chrono::steady_clock::now();
        if (if_camera_ && pipeline_depth_started_)
        {
            auto sensor = depth_selection.get_device().first<rs2::depth_sensor>();
            if (!sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED))
                throw std::runtime_error("Depth sensor does not support Global Time; cannot return Unix exposure timestamps");
            sensor.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.0f);
        }

        for(int i = 0; i < 5; i++)
        {
            if(pipeline_depth_started_)
            {
                depth_frameset_ = depth_pipe_.wait_for_frames(1000);
            }
            if(pipeline_color_started_)
            {
                color_frameset_ = color_pipe_.wait_for_frames(1000);
            }
        }
        std::cout << "init_camera Ok .." << std::endl;
    }
    
    bool RealsenseCamera::find_device_(std::string& serial)
    {
        auto devices = ctx_.query_devices();
        device_count_ = devices.size();
        std::cout << "Number of devices: " << device_count_ << std::endl;
        while (!device_count_ && wait_for_device_)
        {
            std::cout << "No device detected. Is it plugged in?" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            devices = ctx_.query_devices();
            device_count_ = devices.size();
            std::cout << "Number of devices: " << device_count_ << std::endl;
        }
        if (!device_count_)
        {
            return false;
        }
        auto dev = devices[0];
        serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        std::cout << "Serial number: " << serial << std::endl;
        return true;
    }
    
    bool RealsenseCamera::is_connected_() const
    {
        if (!if_camera_)
        {
            return true;
        }
        if (!device_)
        {
            return false;
        }
        try
        {
            return device_hub_.is_connected(device_);
        }
        catch (const rs2::error& e)
        {
            std::cerr << "相机连接状态查询失败: " << e.what() << std::endl;
            return false;
        }
    }
    
    void RealsenseCamera::stop_pipelines_()
    {
        if (pipeline_depth_started_)
        {
            try
            {
                depth_pipe_.stop();
            }
            catch (const rs2::error& e)
            {
                std::cerr << "深度相机流停止失败:  " << e.what() << std::endl;
            }
        }
        if (pipeline_color_started_)
        {
            try
            {
                color_pipe_.stop();
            }
            catch (const rs2::error& e)
            {
                std::cerr << "彩色相机流停止失败:  " << e.what() << std::endl;
            }
        }
        depth_pipe_ = rs2::pipeline(ctx_);
        color_pipe_ = rs2::pipeline(ctx_);
        depth_cfg_ = rs2::config();
        color_cfg_ = rs2::config();
        device_ = rs2::device();
    }
    
    bool RealsenseCamera::try_reconnect_()
    {
        if (!if_camera_)
        {
            std::cerr << "回放模式不支持相机重连" << std::endl;
            return false;
        }
        for (int attempt = 1; attempt <= restart_count_; attempt++)
        {
            std::cerr << "相机断连，尝试重连 (" << attempt << "/" << restart_count_ << ") ..." << std::endl;
            try
            {
                stop_pipelines_();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                wait_for_device_ = false;
                init_camera_();
                wait_for_device_ = true;
                std::cerr << "相机重连成功" << std::endl;
                return true;
            }
            catch (const std::exception& e)
            {
                wait_for_device_ = true;
                std::cerr << "相机重连失败: " << e.what() << std::endl;
            }
        }
        return false;
    }
    
    void RealsenseCamera::handle_disconnect_()
    {
        if (try_reconnect_())
        {
            return;
        }
        std::cerr << "相机重连失败，已尝试 " << restart_count_ << " 次，程序安全退出" << std::endl;
        Release();
        std::exit(EXIT_FAILURE);
    }
    
    inline void RealsenseCamera::try_add_point_(PointCloud& cloud, int x, int y, const cv::Mat& depth)
    {
        if (x < 0 || x >= depth_width_ || y < 0 || y >= depth_height_)
        {
            return;
        }
        const ushort depth_value = depth.ptr<uint16_t>(y)[x];
        if (depth_value == 0)
        {
            return;
        }
        float depth_meters = depth_value * 0.001f;
        if (cloud_depth_max_ > 0.0f && depth_meters > cloud_depth_max_)
        {
            return;
        }
        float point[3];
        float pixel[2] = {static_cast<float>(x), static_cast<float>(y)};
        rs2_deproject_pixel_to_point(point, &depth_intrin_, pixel, depth_meters);

        PointXYZ pclpoint;
        pclpoint.x = point[0];
        pclpoint.y = point[1];
        pclpoint.z = point[2];

        if (pclpoint.z > 0.0f)
        {
            cloud.push_back(pclpoint);
        }
    }
    
    uint64_t RealsenseCamera::update(cv::Mat& frame)
    {
        return Update_color(frame);
    }

    bool RealsenseCamera::stream_update(Stream s, cv::Mat& out)
    {
        switch (s)
        {
        case Stream::COLOR: return Update_color(out) != 0;
        case Stream::DEPTH: return Update_depth(out) != 0;
        }
        return false;
    }

    uint64_t RealsenseCamera::stabilize(TsState& st, long long sensor_ms)
    {
        st.count++;
        if (st.count <= ts_warmup_)
        {
            return 0;
        }
        st.offset_sum += static_cast<long long>(buffer::Timestamp::now()) - sensor_ms;
        if ((st.count - ts_warmup_) % ts_avg_n_ == 0)
        {
            st.offset = st.offset_sum / ts_avg_n_;
            st.offset_sum = 0;
        }
        const long long stabilized = sensor_ms + st.offset;
        return stabilized > 0 ? static_cast<uint64_t>(stabilized) : 0;
    }

    uint64_t RealsenseCamera::Update_color(cv::Mat& color)
    {
        uint64_t timestamp = 0;
        if (!is_connected_())
        {
            handle_disconnect_();
            return timestamp;
        }
        try
        {
            color_frameset_ = color_pipe_.wait_for_frames();
            auto color_frame = color_frameset_.get_color_frame();
            if (!color_frame)
            {
                return timestamp;
            }
            timestamp = stabilize(ts_color_, static_cast<long long>(color_frame.get_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP)));
            color_img_ = cv::Mat(color_height_, color_width_, CV_8UC3,
                                 (void*)color_frame.get_data(), cv::Mat::AUTO_STEP);
            color_img_.copyTo(color);
            return timestamp;
        }
        catch (const std::exception& e)
        {
            std::cerr << "Error: " << e.what() << std::endl;
            if (!is_connected_())
            {
                handle_disconnect_();
            }
            return timestamp;
        }
    }
    
    uint64_t RealsenseCamera::Update_depth(cv::Mat& depth)
    {
        uint64_t timestamp = 0;
        if (!is_connected_())
        {
            handle_disconnect_();
            return timestamp;
        }
        try
        {
            depth_frameset_ = depth_pipe_.wait_for_frames();
            auto depth_frame = depth_frameset_.get_depth_frame();
            if (!depth_frame)
            {
                return timestamp;
            }

            if (depth_frame.get_frame_timestamp_domain() != RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME ||
                !depth_frame.supports_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP) ||
                !depth_frame.supports_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP))
            {
                if (!depth_time_warning_)
                {
                    std::cerr << "[RealSense depth] Unix exposure timestamp unavailable: "
                              << "waiting for Global Time and exposure metadata. "
                              << "Returning 0; bag playback requires recorded Global Time."
                              << std::endl;
                    depth_time_warning_ = true;
                }
                depth.release();
                return 0;
            }
            const int64_t sensor_us = depth_frame.get_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP);
            const int64_t frame_us = depth_frame.get_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP);
            // UVC timestamp counter wraps at 2^32 us. Use the nearest signed
            // difference so a frame straddling wrap does not jump by ~71 minutes.
            constexpr int64_t wrap_us = int64_t{1} << 32;
            int64_t exposure_offset_us = (sensor_us - frame_us) % wrap_us;
            if (exposure_offset_us > wrap_us / 2) exposure_offset_us -= wrap_us;
            if (exposure_offset_us < -wrap_us / 2) exposure_offset_us += wrap_us;
            const double exposure_unix_us = depth_frame.get_timestamp() * 1000.0 +
                                            static_cast<double>(exposure_offset_us);
            if (!std::isfinite(exposure_unix_us) || exposure_unix_us < 1.0 || exposure_unix_us >= static_cast<double>(INT64_MAX))
            {
                depth.release();
                return 0;
            }
            // GLOBAL_TIME means a mapping exists, not that it has converged.
            // SDK 2.54 marks it ready on the first clock sample and smooths the
            // coefficients over ~1 s. Give the live device five seconds to settle.
            const uint64_t host_now_us = buffer::Timestamp::now();
            const double age_us = static_cast<double>(host_now_us) - exposure_unix_us;
            const bool warming_up = if_camera_ &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                               depth_global_started_).count() < 5.0;
            const bool future = if_camera_ && age_us < 0.0;
            // Log raw ingredients, not just the result: this distinguishes
            // SDK clock mapping errors from an incorrect exposure correction.
            if ((depth_time_diag_count_++ % 90) == 0)
            {
                std::cerr << "[RealSense depth clock] global_unix_us="
                          << static_cast<int64_t>(std::llround(depth_frame.get_timestamp() * 1000.0))
                          << " frame_hw_us=" << frame_us << " sensor_hw_us=" << sensor_us
                          << " exposure_offset_us=" << exposure_offset_us
                          << " host_now_us=" << host_now_us << " age_us=" << age_us
                          << " warming_up=" << warming_up << " future=" << future
                          << std::endl;
            }
            if (warming_up || future)
            {
                if (!depth_time_warning_)
                    std::cerr << "[RealSense depth] rejecting untrusted Unix exposure timestamp: "
                              << (warming_up ? "Global Time warmup" : "exposure lies in the future")
                              << "; returning 0, no artificial time offset applied" << std::endl;
                depth_time_warning_ = true;
                depth.release();
                return 0;
            }
            timestamp = static_cast<uint64_t>(std::llround(exposure_unix_us));
            if (depth_time_warning_)
                std::cout << "[RealSense depth] Global Time ready: returning Unix exposure midpoint (us)"
                          << std::endl;
            depth_time_warning_ = false;
            depth_img_ = cv::Mat(depth_height_, depth_width_, CV_16UC1,
                                 (void*)depth_frame.get_data(), cv::Mat::AUTO_STEP);
            depth_img_.copyTo(depth);
            return timestamp;
        }
        catch (const std::exception& e)
        {
            std::cerr << "Error: " << e.what() << std::endl;
            if (!is_connected_())
            {
                handle_disconnect_();
            }
            return timestamp;
        }
    }
    
    
    cv::Rect RealsenseCamera::Color_rect2Depth_rect(const cv::Rect& color_rect, const cv::Mat& depth)
    {
        std::vector<cv::Point2f> corners =
        {
            {static_cast<float>(color_rect.x),static_cast<float>(color_rect.y)},
            {static_cast<float>(color_rect.x + color_rect.width), static_cast<float>(color_rect.y)},
            {static_cast<float>(color_rect.x), static_cast<float>(color_rect.y + color_rect.height)},
            {static_cast<float>(color_rect.x + color_rect.width),  static_cast<float>(color_rect.y + color_rect.height)}
        };
    
        float min_u = 1e9, min_v = 1e9, max_u = -1e9, max_v = -1e9;
        for (auto& pt : corners)
        {
            int ix = std::clamp((int)std::round(pt.x), 0, color_intrin_.width  - 1);
            int iy = std::clamp((int)std::round(pt.y), 0, color_intrin_.height - 1);
            float d = depth.at<uint16_t>(iy, ix) * 0.001f;
            if (d <= 0.0f) d = 1.0f;
    
            float cp[3], dp[3], dpix[2];
            float pixel_coord[2] = { static_cast<float>(pt.x), static_cast<float>(pt.y) };
            rs2_deproject_pixel_to_point(cp, &color_intrin_, pixel_coord, d);
            rs2_transform_point_to_point(dp, &color2depth_, cp);
            rs2_project_point_to_pixel(dpix, &depth_intrin_, dp);
    
            min_u = std::min(min_u, dpix[0]); max_u = std::max(max_u, dpix[0]);
            min_v = std::min(min_v, dpix[1]); max_v = std::max(max_v, dpix[1]);
        }
    
        cv::Rect rect(static_cast<int>(min_u), static_cast<int>(min_v), static_cast<int>(max_u - min_u), static_cast<int>(max_v - min_v));
        rect.x      = std::max(rect.x, 0); // clamp
        rect.y      = std::max(rect.y, 0);
        rect.width  = std::min(rect.width,  depth_intrin_.width  - rect.x);
        rect.height = std::min(rect.height, depth_intrin_.height - rect.y);
        return rect;
    }
    
    bool RealsenseCamera::cloud(const cv::Mat& depth, PointCloud& points, const cv::Mat& roi_mask, cv::Rect roi)
    {
        pointcloud_(points, depth, roi_mask, roi, /*full=*/true);
        return !points.empty();
    }

    // 核心点云生成，三选一，优先级：mask > roi > 全图(按 gap 采样)
    void RealsenseCamera::pointcloud_(PointCloud& cloud, const cv::Mat& depth, const cv::Mat& mask, const cv::Rect& roi, bool full)
    {
        (void)full;
        cloud.clear();
        if (depth.empty() || depth.type() != CV_16UC1)
        {
            return;
        }

        // 1) 逐非零像素
        if (!mask.empty())
        {
            cv::Mat mask8u;
            if (mask.type() != CV_8UC1)
            {
                cv::threshold(mask, mask8u, 127, 255, cv::THRESH_BINARY);
            }
            else
            {
                mask8u = mask;
            }
            if (mask8u.size() != depth.size())
            {
                return;
            }
            std::vector<cv::Point> white_points;
            cv::findNonZero(mask8u, white_points);
            if (white_points.empty())
            {
                return;
            }
            cloud.reserve(white_points.size());
            for (const auto& pt : white_points)
            {
                try_add_point_(cloud, pt.x, pt.y, depth);
            }
            return;
        }

        // 2) 区域内按 gap 采样（全图 = roi 为空时的特例）
        cv::Rect r = roi & cv::Rect(0, 0, depth.cols, depth.rows);  // 与图像范围求交（越界安全）
        for (int i = r.y; i < (r.y + r.height); i += gap_val_height_)
        {
            for (int j = r.x; j < (r.x + r.width); j += gap_val_width_)
            {
                try_add_point_(cloud, j, i, depth);
            }
        }
    }

    // 兼容旧接口
    PointCloud RealsenseCamera::Get_pointcloud(const cv::Mat& depth, const cv::Mat& mask)
    {
        PointCloud cloud;
        pointcloud_(cloud, depth, mask, cv::Rect(), false);
        return cloud;
    }

    PointCloud RealsenseCamera::Get_pointcloud(const cv::Mat& depth, const cv::Rect& roi)
    {
        PointCloud cloud;
        pointcloud_(cloud, depth, cv::Mat(), roi, false);
        return cloud;
    }
    
    void RealsenseCamera::Release()
    {
        if (pipeline_depth_started_)
        {
            try
            {
                depth_pipe_.stop();
            }
            catch (const rs2::error& e)
            {
                std::cerr << "深度相机流停止失败:  " << e.what() << std::endl;
            }
        }
    
        if (pipeline_color_started_)
        {
            try
            {
                color_pipe_.stop();
            }
            catch (const rs2::error& e)
            {
                std::cerr << "彩色相机流停止失败:  " << e.what() << std::endl;
            }
        }
        if (json_file_.is_open())
        {
            json_file_.close();
        }
        color_img_.release();
        depth_img_.release();
        depth_cloud_.release();
        device_ = rs2::device();
        pipeline_depth_started_ = false;
        pipeline_color_started_ = false;
        json_loaded_ = false;
        std::cout << "深度相机资源释放完成" << std::endl;
    }
}
