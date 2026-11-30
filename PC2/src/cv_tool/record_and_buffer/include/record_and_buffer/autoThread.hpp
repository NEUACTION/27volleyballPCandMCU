// Author: 澜汐善溟渊(Hafilsave)
/******************************************
 * 无左右分治策略
 ******************************************/
#ifndef AUTO_THREAD_HPP
#define AUTO_THREAD_HPP

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstddef>
#include <cstring>
#include <functional>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include "buffer.hpp"

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace buffer
{
    enum class AUTO_THREAD_MODE
    {
        BLOCKING,
        NON_BLOCKING
    };

    template <typename InputData, typename OutputData = InputData>
    class AutoThread
    {
    public:
        AutoThread() = default;
        template<typename F>
        AutoThread(buffer::DataChannel<InputData>* input_channel,
                buffer::DataChannel<OutputData>* output_channel,
                F&& process_func,
                std::atomic<bool>& should_exit,
                std::atomic<bool>& should_pause,
                AUTO_THREAD_MODE mode = AUTO_THREAD_MODE::BLOCKING,
                int priority = -1)
            : input_channel_(input_channel),
            output_channel_(output_channel),
            should_exit_(should_exit),
            should_pause_(should_pause),
            priority_(priority),
            mode_(mode)
        {
            process_func_ = [f = std::forward<F>(process_func)]
            (const InputData& data) -> OutputData
            {
                return f(data);
            };
            start_thread_();
        }

        ~AutoThread()
        {
            Release();
        }

        AutoThread(const AutoThread&) = delete;
        AutoThread& operator=(const AutoThread&) = delete;

        void Release()
        {
            if(thread_.joinable())
                thread_.join();
        }
    private:
        void run()
        {
            if(mode_ == AUTO_THREAD_MODE::BLOCKING)
            {
                run_blocking_();
            }
            else
            {
                run_non_blocking_();
            }
        }

        void run_blocking_()
        {
            while(!should_exit_.load())
            {
                if(should_pause_.load())
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    continue;   
                }
                else
                {
                    InputData input_data;
                    // 获取数据
                    if(input_channel_ != nullptr)
                    {
                        if(!input_channel_->read(input_data))
                        {
                            std::this_thread::sleep_for(std::chrono::microseconds(1));
                            continue;
                        }
                    }
        
                    // 处理数据
                    OutputData output_data;
                    try
                    {
                        output_data = process_func_(input_data);
                    }
                    catch(const std::exception& e)
                    {
                        std::cerr << e.what() << '\n';
                    }
                    
                    // 输出数据
                    if(output_channel_ != nullptr)
                    {
                        output_channel_->write(std::move(output_data));
                    }
                    std::this_thread::sleep_for(std::chrono::microseconds(100));
                }
            }
        }
        
        void run_non_blocking_()
        {
            InputData last_data{};
            bool has_last = false;

            while(!should_exit_.load())
            {
                if(should_pause_.load())
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    continue;
                }
                else
                {
                    InputData input_data;
                    // 获取数据
                    if(input_channel_ != nullptr)
                    {
                        if(input_channel_->read(input_data))
                        {
                            last_data = input_data;
                            has_last = true;
                        }
                    }

                    if(!has_last)
                    {
                        continue;
                    }
        
                    // 处理数据
                    OutputData output_data;
                    try
                    {
                        output_data = process_func_(last_data);
                    }
                    catch(const std::exception& e)
                    {
                        std::cerr << e.what() << '\n';
                    }
                    
                    // 输出数据
                    if(output_channel_ != nullptr)
                    {
                        output_channel_->write(std::move(output_data));
                    }
                    std::this_thread::sleep_for(std::chrono::microseconds(100));
                }
            }
        }

        void start_thread_()
        {
            if(priority_ >= 0)
            {
                set_realtime_priority_(priority_);
            }
            thread_ = std::thread(&AutoThread::run, this);
        }

        void set_realtime_priority_(int priority)
        {
            cpu_set_t cpuset;
            CPU_ZERO(&cpuset);
            CPU_SET(priority_, &cpuset);
            pthread_setaffinity_np(thread_.native_handle(), sizeof(cpu_set_t), &cpuset);
        }

        int priority_;
        buffer::DataChannel<InputData>* input_channel_;
        buffer::DataChannel<OutputData>* output_channel_;
        std::function<OutputData(const InputData&)> process_func_;
        std::atomic<bool>& should_exit_;
        std::atomic<bool>& should_pause_;
        std::thread thread_;
        AUTO_THREAD_MODE mode_;
    };

} // namespace buffer

#endif