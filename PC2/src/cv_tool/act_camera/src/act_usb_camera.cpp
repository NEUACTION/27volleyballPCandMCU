// Author: 澜汐善溟渊(Hafilsave)
#include "act_camera/act_usb_camera.hpp"

namespace act
{
    USBCamera::USBCamera(const std::string& config_path) : camera_id_(-1), timestamp_delay_(5, 0)
    {
        cv::FileStorage fs(config_path, cv::FileStorage::READ);
        if(!fs.isOpened())
        {
            std::cerr << "Error: Failed to open config file: " << config_path << std::endl;
            return;
        }
        std::string tmp_path;
        fs["name"] >> camera_string_;
        fs["path"] >> path_;
        fs["camera_type"] >> camera_type_;
        fs["width"] >> width_;
        fs["height"] >> height_;
        fs["fps"] >> fps_;
        fs["exposure"] >> exposure_;
        fs["gain"] >> gain_;
        fs["wb_temperature"] >> wb_temperature_;
        fs["max_failures"] >> max_failures_;
        fs["if_camera"] >> if_camera_;
        fs["video_path"] >> video_path_;

        fs.release();
        if (if_camera_)
        {
            findCameras_();
        }
        Init_();
    }

    void USBCamera::set_cam_()
    {
        if(cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G')))
        {
            cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
            cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
            cap_.set(cv::CAP_PROP_FPS, fps_);
            cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);
            cap_.set(cv::CAP_PROP_EXPOSURE, exposure_);
            cap_.set(cv::CAP_PROP_GAIN, gain_);
            cap_.set(cv::CAP_PROP_WB_TEMPERATURE, wb_temperature_);
        }
        else
        {
            throw("无法设置" + camera_string_ + "相机参数");
        }
    }
    
    void USBCamera::Init_()
    {
        if(!if_camera_)
        {
            // 回放模式：打开视频文件，不做硬件探测和参数设置
            cap_.open(video_path_, cv::CAP_FFMPEG);
            if(!cap_.isOpened())
            {
                throw std::runtime_error("无法打开视频文件: " + video_path_);
            }
            std::cout << camera_string_ << "回放模式, 文件: " << video_path_ << std::endl;
            std::cout << camera_string_ << "视频尺寸: " << cap_.get(cv::CAP_PROP_FRAME_WIDTH) << "x" << cap_.get(cv::CAP_PROP_FRAME_HEIGHT) << std::endl;
            std::cout << camera_string_ << "视频帧率: " << cap_.get(cv::CAP_PROP_FPS) << std::endl;
            std::cout << camera_string_ << "视频总帧数: " << cap_.get(cv::CAP_PROP_FRAME_COUNT) << std::endl;
            return;
        }
        cap_.open(camera_id_, cv::CAP_V4L2);
        if(!cap_.isOpened())
        {
            throw("无法打开" + camera_string_ + "相机");
        }
        set_cam_();
        double fps = cap_.get(cv::CAP_PROP_FPS);
        double exposure = cap_.get(cv::CAP_PROP_EXPOSURE);
        double gain = cap_.get(cv::CAP_PROP_GAIN);
        double wb_temperature = cap_.get(cv::CAP_PROP_WB_TEMPERATURE);
        std::cout << camera_string_ << "相机曝光时间: " << exposure << std::endl;
        std::cout << camera_string_ << "相机帧率: " << fps << std::endl;
        std::cout << camera_string_ << "相机增益: " << gain << std::endl;
        std::cout << camera_string_ << "相机白平衡温度: " << wb_temperature << std::endl;
    }

    void USBCamera::findCameras_()
    {
        
        DIR* dir = opendir("/dev");
        if(!dir)
        {
            throw std::runtime_error("无法打开目录 /dev");
        }
        struct dirent* entry;
        std::vector<int> indices;
        while((entry = readdir(dir)) != nullptr)
        {
            if(strncmp(entry->d_name, "video", 5) == 0)
            {
                char* endptr;
                long num = strtol(entry->d_name + 5, &endptr, 10);
                if(*endptr == '\0' && num >= 0 && num <= INT_MAX)
                {
                    indices.push_back(static_cast<int>(num));
                }
            }
        }
        closedir(dir);
        std::sort(indices.begin(), indices.end());
        for(int i : indices)
        {
            std::string cam_path = "/dev/video" + std::to_string(i);
            if(access(cam_path.c_str(), F_OK) == 0)
            {
                std::string cmd = "v4l2-ctl -d " + cam_path + " --info 2>/dev/null";
                std::string info = extractInfo_(cmd);
                std::string cmd2 = "v4l2-ctl -d " + cam_path + " --list-formats-ext 2>/dev/null";
                std::string info2 = extractInfo_(cmd2);
                if(!info.empty() && info2.find("Size:") != std::string::npos)
                {
                    std::string card_type = extractFieldFromInfo_(info, "Card type");
                    if(card_type.find(camera_type_) != std::string::npos)
                    {
                        std::string bus_info = extractFieldFromInfo_(info, "Bus info");
                        if(bus_info == path_)
                        {
                            camera_id_ = i;
                            break;
                        }   
                    }
                }
            }
        }
        if(camera_id_ == -1)
        {
            std::string error = camera_string_
                    + "相机未检测到。\n"
                    + "可能存在的原因：\n"
                    + "1. 相机被其他程序占用。检查是否有其他程序正在使用，比如上一次的运行，关闭它们。\n"
                    + "2. 相机路径与预期不符。检查相机是否连接到正确的USB端口。\n"
                    + "3. 相机卡死或固件异常。尝试断电后重新插拔相机。\n"
                    + "4. v4l2-ctl 命令未安装。使用 sudo apt install v4l-utils 安装。\n"
                    + "5. USB供电不足，查看BIOS是否开启USB供电模式。\n"
                    + "\n"
                    + "调试命令。\n"
                    + "ls /dev/video*\n"
                    + "v4l2-ctl --list-devices\n"
                    + "dmesg | tail -20\n";
            throw std::runtime_error(error);
        }
        else
        {
            std::cout << camera_string_ << "相机已经找到， ID: " << camera_id_ << std::endl;
        }
    }
    
    // 辅助函数
    std::string USBCamera::trimLeading_(const std::string& s)
    {
        size_t start = s.find_first_not_of(" \t");
        return (start == std::string::npos) ? "" : s.substr(start);
    }
    std::string USBCamera::extractInfo_(const std::string& cmd)
    {
        std::array<char, 128> buffer;
        std::string result;
        std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd.c_str(), "r"), pclose);
        if (!pipe)
        {
            return "";
        }
        while(fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr)
        {
            result += buffer.data();
        }
        return result;
    }
    std::string USBCamera::extractFieldFromInfo_(const std::string& info, const std::string& field)
    {
        std::istringstream stream(info);
        std::string line;
        while(std::getline(stream, line))
        {
            std::string trimmed = trimLeading_(line);
            if(trimmed.substr(0, field.size()) == field && trimmed.size() >= field.size())
            {
                size_t pos = field.size();
                while(pos < trimmed.size() && (trimmed[pos] == ' ' || trimmed[pos] == '\t'))
                {
                    pos++;
                }
                if(pos < trimmed.size() && trimmed[pos] == ':')
                {
                    std::string value = trimmed.substr(pos + 1);
                    value.erase(0, value.find_first_not_of(" \t"));
                    value.erase(value.find_last_not_of(" \t\r\n") + 1);
                    return value;
                }
            }
        }
        return "";
    }
    
    bool USBCamera::reconnect_()
    {
        if(!if_camera_)
        {
            std::cerr << "回放模式不支持重连" << std::endl;   // 仿照 RealsenseCamera::try_reconnect_
            return false;
        }
        if(cap_.isOpened())
        {
            cap_.release();
        }
        cap_.open(camera_id_, cv::CAP_V4L2);
        if(!cap_.isOpened())
        {
            std::cerr << "无法重新连接" << camera_string_ << "相机，硬件断连！" << std::endl;
            return false;
        }
        else
        {
            set_cam_();
        }
        consecutive_failures_ = 0;
        std::cout << "成功重新连接" << camera_string_ << "相机" << std::endl;
        return true;
    }

    uint64_t USBCamera::update(cv::Mat& frame)
    {
        return stream_update(Stream::COLOR, frame) ? timestamp_ : 0;
    }

    bool USBCamera::stream_update(Stream s, cv::Mat& out)
    {
        if (s != Stream::COLOR)
        {
            return false;   // USB 相机没有深度流
        }
        if(!cap_.isOpened())
        {
            if(!reconnect_())
            {
                out = cv::Mat();
                return false;
            }
        }
        timestamp_ = buffer::Timestamp::now_ms();
        if(cap_.grab())
        {
            if(cap_.retrieve(out))
            {
                consecutive_failures_ = 0;
                return true;
            }
            else
            {
                consecutive_failures_++;
                if(consecutive_failures_ >= max_failures_)
                {
                    if(if_camera_)
                    {
                        reconnect_();
                    }
                    else
                    {
                        // 回放模式：视频播完，回到开头循环播放
                        cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
                        consecutive_failures_ = 0;
                    }
                }
                out = cv::Mat();
            }
        }
        else
        {
            consecutive_failures_++;
            if(consecutive_failures_ >= max_failures_)
            {
                if(if_camera_)
                {
                    reconnect_();
                }
                else
                {
                    cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
                    consecutive_failures_ = 0;
                }
            }
            out = cv::Mat();
        }
        return false;
    }

    void USBCamera::Release()
    {
        if (cap_.isOpened())
        {
            cap_.release();
        }
    }
}