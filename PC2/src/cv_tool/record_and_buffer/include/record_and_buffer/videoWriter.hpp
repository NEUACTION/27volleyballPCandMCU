#ifndef V_WRITER
#define V_WRITER


#include <opencv2/opencv.hpp>
#include <string>
#include <filesystem>
#include <chrono>
#include <ctime>
#include <mutex>
#include <thread>
#include <atomic>
#include <vector>
#include <iostream>
#include "kits.hpp"

class vWriter
{
private:
    std::string path_;
    std::string name_;
    cv::VideoWriter vw_;
    std::vector<cv::Mat> ring_pictures_bufferpool_;
    int read_nail_ = 0, write_nail_ = 0;
    int buffer_size_ = 4;
    int fps_;
    int fourcc_;
    cv::Size size_;int type_;
    cv::Mat recieve_picture_;
    cv::Mat picture_to_write_;
    std::atomic<bool> end{false};
    std::mutex buffer_mutex;
    std::thread video_writing_;

    int wait_clear_ = 5;
    
    bool get_picture();
    void writing_thread();

public:
    vWriter(std::string path, std::string name, int buffer_size, int fps, int fourcc,cv::Size size, int type); 
    ~vWriter();
    void video_write_in(cv::Mat frame);
};


inline vWriter::vWriter(std::string path, std::string name, int buffer_size, int fps = 90, 
    int fourcc = 0, cv::Size size = cv::Size(1920, 1200), int type = CV_8UC3) 
        : path_(path), name_(name), buffer_size_(buffer_size)
{
    std::filesystem::create_directory(path_);
    
    if(fourcc == 0) fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
    
    char time_buffer[64];
    timeKits::now(time_buffer);
    std::string video_name = path_ + '/' + name_ + '_' + time_buffer + ".avi";
    
    
    for(int i = 0; i < buffer_size_; i++)
    {
        cv::Mat new_buffer(recieve_picture_.size(), recieve_picture_.type());
        ring_pictures_bufferpool_.push_back(new_buffer);
    }

    vw_.open(video_name, fourcc, fps, size, true);
    if(!vw_.isOpened()) 
    {
        std::cout << "can't save video";
        end = true;
    }else
    {
        picture_to_write_.create(size, type);
        recieve_picture_.create(size, type);
        video_writing_ = std::thread(&vWriter::writing_thread, this);
    }
}
inline vWriter::~vWriter()
{
    end = true;
    if(video_writing_.joinable()) video_writing_.join();
    ring_pictures_bufferpool_.clear(); 
    vw_.release();
}

inline void vWriter::video_write_in(cv::Mat frame)
{
    if(wait_clear_)
    {
        wait_clear_--;
        return;
    }
    frame.copyTo(recieve_picture_);
std::lock_guard<std::mutex> lock(buffer_mutex);
    std::swap(recieve_picture_, ring_pictures_bufferpool_[write_nail_]);
    write_nail_ = (write_nail_ + 1)%buffer_size_;
}

inline bool vWriter::get_picture()
{
std::lock_guard<std::mutex> lock(buffer_mutex);
    if(read_nail_ == write_nail_) return false;
    std::swap(picture_to_write_, ring_pictures_bufferpool_[read_nail_]);
    read_nail_ = (read_nail_ + 1)%buffer_size_;
    return true;
}

inline void vWriter::writing_thread()
{
    while(true)
    {
        if(end && read_nail_ == write_nail_) break;
        if(!get_picture() && picture_to_write_.empty()) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        if(vw_.isOpened()) vw_.write(picture_to_write_);
    }
}
#endif