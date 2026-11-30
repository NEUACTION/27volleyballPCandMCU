// Author: 澜汐善溟渊(Hafilsave)
#pragma once

#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <sys/time.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include "record_and_buffer/videoWriter.hpp"

namespace buffer
{
    struct GuiImpl
    {
        struct Job
        {
            std::string name;
            cv::Mat img;
        };

        std::mutex mtx;
        std::condition_variable cv_;
        std::queue<Job> jobs;
        bool stop = false;
        std::thread thread_;

        ~GuiImpl();
        void Start();
        void StopNow();
        void Show(const std::string& name, const cv::Mat& img);
    };
    GuiImpl& impl();

    class GUISequencer
    {
    public:
        static void ensure_started();
        static void show(const std::string& name, const cv::Mat& img, int waitKey_ms = 1);
        static void shutdown();
    };

    class IKeyboardTarget
    {
    public:
        virtual ~IKeyboardTarget() = default;

        virtual std::string log_tag() const = 0;      // 日志前缀（窗口名）
        virtual void on_pause() = 0;                   // 空格
        virtual void on_step() = 0;                    // D / ← / →（仅暂停时有意义）
        virtual void on_manual_capture() = 0;          // P
        virtual void on_auto_capture() = 0;            // M
        virtual void on_record() = 0;                  // R
        virtual void on_fps() = 0;                     // F
        virtual bool on_custom(char c) = 0;            // 已注册的自定义键，未命中返回 false
    };

    class KeyboardListener
    {
    public:
        explicit KeyboardListener(std::atomic<bool>& should_exit);
        ~KeyboardListener();
        KeyboardListener(const KeyboardListener&) = delete;
        KeyboardListener& operator=(const KeyboardListener&) = delete;

        void add_handler(IKeyboardTarget& h);
        void remove_handler(IKeyboardTarget& h);
        void start();
        void stop();
    private:
        void keyboard_thread_func_();
        void setup_terminal_();
        void restore_terminal_();

        std::atomic<bool>& should_exit_;

        std::list<IKeyboardTarget*> targets_;
        std::mutex targets_mtx_;

        std::atomic<bool> running_{false};
        std::atomic<bool> stop_{false};
        std::thread keyboard_thread_;

        struct termios term_orig_{};
        bool term_saved_ = false;
    };

    //   - listener != nullptr : 挂到外部提供的共享监听器（多窗口共用一个键盘线程），本对象不自带监听
    //   - listener == nullptr 且 listen==true : 内部自建一个监听器并启动（旧的单窗口行为）
    //   - listener == nullptr 且 listen==false : 纯显示对象，不监听任何按键
    class KeyboardHandler : public IKeyboardTarget
    {
    public:
        KeyboardHandler(std::atomic<bool>& should_exit,
                        std::string window_name,
                        std::string capture_dir = "data",
                        KeyboardListener* listener = nullptr,
                        bool listen = false);
        ~KeyboardHandler() override;

        void add_image(const cv::Mat& img);                  // 由采集/主线程调用
        void add_command(char c, std::atomic<bool>* state);  // 构造后注册外部命令键

        // IKeyboardTarget：监听器广播接口的实现（均为原子量级别，键盘线程安全调用）
        std::string log_tag() const override;
        void on_pause() override;
        void on_step() override;
        void on_manual_capture() override;
        void on_auto_capture() override;
        void on_record() override;
        void on_fps() override;
        bool on_custom(char c) override;

        std::condition_variable c_v;                          // 与 updated_ 配对唤醒显示线程
        bool paused() const { return pause_.load(); }

    private:
        void run_loop();
        bool make_output_dirs();                 // 新增：线程启动前把目录全部建好
        void handle_fps_toggle();                // 新增：FPS 文件只在 run_loop 线程开关
        void close_fps_log();
        void process_images();
        void get_fps();

        std::string window_name_;
        std::string dir_path_;                   // 输出根目录，构造时即确定

        std::unique_ptr<vWriter> v_writer_;

        std::map<char, std::atomic<bool>*> commands_;        // 自定义键表（add_command 注册）
        std::mutex cmd_mtx_;                                  // add_command 与 on_custom 互斥

        std::atomic<bool> pause_{false};
        std::atomic<bool> manual_capture_{false};
        std::atomic<bool> step_{false};
        std::atomic<bool> auto_capture_{false};
        std::atomic<bool> show_fps_{false};
        std::atomic<bool> fps_toggle_{false};    // 按键只发请求，run_loop 线程处理文件
        std::atomic<bool> updated_{false};
        std::atomic<bool> recording_{false};

        std::atomic<bool>& should_exit_;         // 外部退出标志（只读判断）
        std::atomic<bool> stop_{false};          // 内部退出标志，供析构安全 join

        // 监听器归属：shared_ 为外部提供（不拥有）；owned_ 为 self-listen 时自建（拥有）
        KeyboardListener* shared_listener_ = nullptr;
        std::unique_ptr<KeyboardListener> owned_listener_;

        std::thread run_loop_thread_;

        std::mutex mtx_;
        cv::Mat bridge_;                         // 原 read_ 未被使用，已删除
        cv::Mat write_;

        struct timeval time_{};

        std::chrono::steady_clock::time_point fps_last_{};
        std::chrono::steady_clock::time_point gap_time_{};
        std::ofstream fpsFiles_;
        bool fps_log_open_ = false;              // 仅 run_loop 线程访问，故不加 atomic
        std::string fpsText;
        int fps_cnt = 0;
        double fps = 0.0;                        // 原来未初始化，第一次 putText 读的是垃圾值

        cv::Point fpsP_position{20, 40};
        double fpsP_fontScale = 1.0;
        cv::Scalar fpsP_color{0, 255, 0};
        int fpsP_thickness = 2;
    };

    class KeyboardHub
    {
    public:
        KeyboardHub(std::atomic<bool>& should_exit, std::string root_dir);
        ~KeyboardHub();
        KeyboardHub(const KeyboardHub&) = delete;
        KeyboardHub& operator=(const KeyboardHub&) = delete;

        // 唯一入口：窗口名懒注册 + 交帧。空帧静默忽略（与 handler 内防御一致）
        void add_image(const std::string& window_name, const cv::Mat& img);

    private:
        std::string dir_for_(const std::string& window_name) const;  // root/safe_name(name)

        std::atomic<bool>& should_exit_;
        std::string root_;                                          // 校验通过的输出根目录
        std::unique_ptr<KeyboardListener> listener_;                // hub 拥有，start 过且只 start 一次

        std::map<std::string, std::unique_ptr<KeyboardHandler>> handlers_;
        std::mutex handlers_mtx_;   // 只护 map 的查找/懒创建；handler 的调用一律放在锁外
    };
}
