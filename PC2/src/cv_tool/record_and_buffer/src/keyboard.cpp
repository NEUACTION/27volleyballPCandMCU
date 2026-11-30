
#include "record_and_buffer/keyboard.hpp"

namespace
{
    std::string safe_name(const std::string& raw)
    {
        std::string out;
        out.reserve(raw.size());
        for (unsigned char ch : raw)
            out += (std::isalnum(ch) || ch == '_' || ch == '-') ? static_cast<char>(ch) : '_';
        if (out.empty()) out = "window";
        return out;
    }
}

namespace buffer
{
    // 静态单例的程序退出兜底：若调用方没显式 GUISequencer::shutdown()，
    // 析构时把 GUI 线程 join 掉，避免"主线程退出、未 join 线程被强杀"的 UB。
    // StopNow() 自身幂等（置 stop + notify + join + joinable 检查），重复调用安全。
    GuiImpl::~GuiImpl()
    {
        StopNow();
    }

    GuiImpl& impl()
    {
        static GuiImpl g;
        static std::once_flag once;
        std::call_once(once, [](){ g.Start(); });
        return g;
    }
    
    void GuiImpl::Start()
    {
        thread_ = std::thread([this]()
        {
            for (;;)
            {
                std::vector<Job> batch;
                {
                    std::unique_lock<std::mutex> lock(mtx);
                    cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !jobs.empty() || stop; });
                    if (stop && jobs.empty())
                    {
                        return;
                    }
                    while (!jobs.empty())
                    {
                        batch.push_back(std::move(jobs.front()));
                        jobs.pop();
                    }
                }
                for (auto& j : batch)
                {
                    if (j.img.empty()) continue;
                    cv::imshow(j.name, j.img);
                    static std::atomic<int> n_im{0};
                    int i = n_im.fetch_add(1);
                    if (i < 5)
                    {
                        std::cerr << "[GUI::imshow #" << i << "] " << j.name << " " << j.img.cols << "x" << j.img.rows << std::endl;
                    }
                }
                cv::waitKey(1);
            }
        });
    }

    void GuiImpl::StopNow()
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            stop = true;
        }
        cv_.notify_all();
        if (thread_.joinable())
        {
            thread_.join();
        }
    }

    void GuiImpl::Show(const std::string& name, const cv::Mat& img)
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            jobs.push(Job{name, img});
        }
        cv_.notify_one();
        static std::atomic<int> n{0};
        int i = n.fetch_add(1);
        if (i < 5)
        {
            std::cerr << "[GUI::Show #" << i << "] name=" << name << " empty=" << img.empty() << " size=" << img.cols << "x" << img.rows << std::endl;
        }
    }

    void GUISequencer::ensure_started()
    {
        impl();
        static std::once_flag log_once;
        std::call_once(log_once, []()
        {
            std::cout << "[GUI] 专用 GUI 线程已启动（串行 imshow/waitKey）" << std::endl;
        });
    }

    void GUISequencer::show(const std::string& name, const cv::Mat& img, int)
    {
        impl().Show(name, img);
    }

    void GUISequencer::shutdown()
    {
        impl().StopNow();
    }

    KeyboardListener::KeyboardListener(std::atomic<bool>& should_exit) : should_exit_(should_exit) {}

    KeyboardListener::~KeyboardListener()
    {
        stop();
    }

    void KeyboardListener::add_handler(IKeyboardTarget& h)
    {
        std::lock_guard<std::mutex> g(targets_mtx_);
        for (auto* t : targets_)
        {
            if (t == &h)
            {
                return;
            }
        }
        targets_.push_back(&h);
    }

    void KeyboardListener::remove_handler(IKeyboardTarget& h)
    {
        std::lock_guard<std::mutex> g(targets_mtx_);
        targets_.remove(&h);
    }

    void KeyboardListener::start()
    {
        bool expected = false;
        if (!running_.compare_exchange_strong(expected, true))
        {
            return;
        }
        stop_ = false;
        keyboard_thread_ = std::thread(&KeyboardListener::keyboard_thread_func_, this);
        std::cout << "[keyboard] 键盘监听线程已启动" << std::endl;
    }

    void KeyboardListener::stop()
    {
        bool expected = true;
        if (!running_.compare_exchange_strong(expected, false))
        {
            return;
        }
        stop_ = true;
        if (keyboard_thread_.joinable())
        {
            keyboard_thread_.join();
            std::cout << "[keyboard] 键盘监听线程已退出" << std::endl;
        }
        if (term_saved_)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &term_orig_);
            term_saved_ = false;
        }
    }

    void KeyboardListener::keyboard_thread_func_()
    {
        setup_terminal_();
        while (!should_exit_.load() && !stop_.load())
        {
            char c = 0;
            if (read(STDIN_FILENO, &c, 1) > 0)
            {
                std::list<IKeyboardTarget*> targets;
                {
                    std::lock_guard<std::mutex> g(targets_mtx_);
                    targets = targets_;
                }

                switch (c)
                {
                    case ' ':
                        for (auto* t : targets)
                        {
                            t->on_pause();
                            std::cout << t->log_tag() << " 暂停/继续" << std::endl;
                        }
                        break;

                    case 'p': case 'P':
                        for (auto* t : targets)
                        {
                            t->on_manual_capture();
                        }
                        std::cout << "手动采集指令(广播)" << std::endl;
                        break;

                    case 'm': case 'M':
                        for (auto* t : targets)
                        {
                            t->on_auto_capture();
                        }
                        std::cout << "自动采集切换(广播)" << std::endl;
                        break;

                    case 'r': case 'R':
                        for (auto* t : targets)
                        {
                            t->on_record();
                        }
                        std::cout << "录像切换(广播)" << std::endl;
                        break;

                    case 'd': case 'D': case '\x7f':
                        for (auto* t : targets)
                        {
                            t->on_step();
                        }
                        break;
                    case 0x1b:   // ESC 序列：方向键
                    {
                        char a = 0, b = 0;
                        if (read(STDIN_FILENO, &a, 1) == 1 && a == '[' &&
                            read(STDIN_FILENO, &b, 1) == 1)
                        {
                            if (b == 'C' || b == 'D')
                            {
                                for (auto* t : targets) t->on_step();
                            }
                        }
                        break;
                    }

                    case 'q': case 'Q':
                        should_exit_ = true;
                        std::cout << "退出程序" << std::endl;
                        break;

                    case 'f': case 'F':
                        for (auto* t : targets)
                        {
                            t->on_fps();
                        }
                        break;

                    default:
                    {
                        bool any = false;
                        for (auto* t : targets)
                        {
                            any = t->on_custom(c) || any;
                        }
                        if (!any)
                        {
                            std::cout << "[keyboard] 未识别的键: 0x" << std::hex << (int)(unsigned char)c << std::dec << std::endl;
                        }
                        break;
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (term_saved_)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &term_orig_);
            term_saved_ = false;
        }
    }

    void KeyboardListener::setup_terminal_()
    {
        if (tcgetattr(STDIN_FILENO, &term_orig_) != 0)
        {
            std::cerr << "[keyboard] tcgetattr 失败，键盘监听可能无法工作" << std::endl;
            term_saved_ = false;
            return;
        }
        term_saved_ = true;

        termios t = term_orig_;
        t.c_lflag &= ~(ICANON | ECHO);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &t);

        const int oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
        if (oldf >= 0) fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);
    }

    void KeyboardListener::restore_terminal_()
    {
        if (term_saved_)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &term_orig_);
            term_saved_ = false;
        }
    }

    KeyboardHandler::KeyboardHandler(std::atomic<bool>& should_exit,
                                     std::string window_name,
                                     std::string capture_dir,
                                     KeyboardListener* listener,
                                     bool listen)
        : window_name_(std::move(window_name)),
          dir_path_(std::move(capture_dir)),
          should_exit_(should_exit),
          shared_listener_(listener)
    {
        // 监听归属决策：
        //   - 外部 listener 非空  -> 挂共享监听（多窗口共用一个键盘线程）
        //   - 无外部 listener 且 listen  -> 自建自启动（保留旧的单窗口行为）
        //   - 都没有                  -> 纯显示对象
        if (shared_listener_ != nullptr)
        {
            shared_listener_->add_handler(*this);
        }
        else if (listen)
        {
            owned_listener_ = std::make_unique<KeyboardListener>(should_exit_);
            owned_listener_->add_handler(*this);
            owned_listener_->start();
        }

        // 必须先起 GUI 线程，再有任何 namedWindow / imshow
        GUISequencer::ensure_started();

        // ★ 修复点 1：目录在启动工作线程【之前】全部建好。
        if (!make_output_dirs())
            std::cerr << "[keyboard] 输出目录未全部就绪，采集/录像/FPS 可能失败" << std::endl;

        cv::namedWindow(window_name_, cv::WINDOW_NORMAL);

        std::cout << window_name_ << " 键盘控制接口已就绪:\n"
                  << "空格:暂停/继续  D/→:步进  P:手动采集  M:自动采集  "
                  << "F:显示FPS  R:开启录像  Q:退出\n";

        run_loop_thread_ = std::thread(&KeyboardHandler::run_loop, this);
    }

    KeyboardHandler::~KeyboardHandler()
    {
        // ★ 修复点 2：先置内部退出标志并唤醒等待者，再 join。
        //   线程循环条件只看外部的 should_exit_，调用方若没先置 true，join 会永久阻塞。
        stop_ = true;
        c_v.notify_all();

        if (run_loop_thread_.joinable())
        {
            run_loop_thread_.join();
            std::cout << "循环线程已退出" << std::endl;
        }
        close_fps_log();

        // 从共享监听器注销，防止键盘线程在析构后继续广播到本对象。
        // 自建的 owned_ listener 在成员析构顺序里自动 stop（先于本对象成员销毁完
        // 之后按声明逆序销毁：owned_ 声明在 run_loop 之后，实际先于 shared 检查无影响）。
        if (shared_listener_ != nullptr)
            shared_listener_->remove_handler(*this);
    }

    // 统一建目录：全部走 error_code 重载，绝不在线程里抛 filesystem 异常
    bool KeyboardHandler::make_output_dirs()
    {
        namespace fs = std::filesystem;
        const fs::path root(dir_path_);
        bool ok = true;

        for (const char* sub : {"capture", "video", "FPS"})
        {
            std::error_code ec;
            fs::create_directories(root / sub, ec);   // 自动逐级创建父目录
            if (ec)
            {
                std::cerr << "[keyboard] 目录创建失败: " << (root / sub).string()
                          << " -> " << ec.message() << std::endl;
                ok = false;
            }
        }

        std::error_code ec_abs;
        const fs::path abs = fs::absolute(root, ec_abs);
        std::cout << "[keyboard] " << window_name_ << " 输出根目录: "
                  << (ec_abs ? root.string() : abs.string()) << std::endl;
        return ok;
    }

    std::string KeyboardHandler::log_tag() const
    {
        return window_name_;
    }

    void KeyboardHandler::on_pause()
    {
        pause_ = !pause_;
        std::cout << window_name_ << (pause_ ? " 已暂停" : " 已继续") << std::endl;
    }

    void KeyboardHandler::on_step()
    {
        if (pause_)
        {
            step_ = true;
            std::cout << window_name_ << " 步进指令" << std::endl;
        }
    }

    void KeyboardHandler::on_manual_capture()
    {
        manual_capture_ = true;
        if (auto_capture_)
        {
            auto_capture_ = false;
            std::cout << window_name_ << " 自动采集已关闭" << std::endl;
        }
        std::cout << window_name_ << " 手动采集指令" << std::endl;
    }

    void KeyboardHandler::on_auto_capture()
    {
        auto_capture_ = !auto_capture_;
        if (manual_capture_)
        {
            manual_capture_ = false;
            std::cout << window_name_ << " 手动采集已关闭" << std::endl;
        }
        std::cout << window_name_
                  << (auto_capture_ ? " 自动采集已开启" : " 自动采集已关闭") << std::endl;
    }

    void KeyboardHandler::on_record()
    {
        recording_ = !recording_;
        std::cout << window_name_
                  << (recording_ ? " 录像已开启" : " 录像已关闭") << std::endl;
    }

    void KeyboardHandler::on_fps()
    {
        // ★ 按键只发请求，文件 open/close 交给 run_loop 线程，消除 fpsFiles_ 跨线程竞争
        fps_toggle_ = true;
    }

    bool KeyboardHandler::on_custom(char c)
    {
        std::lock_guard<std::mutex> g(cmd_mtx_);   // 与 add_command 互斥
        auto it = commands_.find(c);
        if (it == commands_.end())
            return false;
        *(it->second) = !*(it->second);
        std::cout << window_name_ << " 自定义键 0x" << std::hex << (int)(unsigned char)c
                  << std::dec << " 翻转" << std::endl;
        return true;
    }

    void KeyboardHandler::add_command(char c, std::atomic<bool>* state)
    {
        if (state == nullptr)
            throw std::runtime_error("keyboard: null command state");

        std::lock_guard<std::mutex> g(cmd_mtx_);   // ★ 与键盘线程的读互斥
        if (commands_.find(c) != commands_.end())
            throw std::runtime_error(std::string("keyboard: the command already exists: ") + c);
        commands_.emplace(c, state);
    }

    void KeyboardHandler::run_loop()
    {
        while (!should_exit_ && !stop_)
        {
            if (fps_toggle_)
            {
                fps_toggle_ = false;
                handle_fps_toggle();
            }

            process_images();
            if (should_exit_ || stop_) break;

            if (pause_)
            {
                while (pause_ && !step_ && !should_exit_ && !stop_)
                    std::this_thread::sleep_for(std::chrono::milliseconds(9));
                if (step_) step_ = false;
            }
        }
        close_fps_log();
    }

    // 只在 run_loop 线程执行，fpsFiles_ / fps_log_open_ 因此无需再加锁
    void KeyboardHandler::handle_fps_toggle()
    {
        namespace fs = std::filesystem;

        if (fps_log_open_)
        {
            close_fps_log();
            show_fps_ = false;
            std::cout << window_name_ << " 已隐藏FPS" << std::endl;
            return;
        }

        fps_cnt = 0;
        fps_last_ = std::chrono::steady_clock::now();
        gap_time_ = fps_last_;

        const fs::path dir = fs::path(dir_path_) / "FPS";
        std::error_code ec;
        fs::create_directories(dir, ec);           // 幂等，且不抛异常
        if (ec)
            std::cerr << "[keyboard] FPS 目录创建失败: " << dir.string()
                      << " -> " << ec.message() << std::endl;

        const fs::path file = dir / (safe_name(window_name_) + "_fps.txt");
        fpsFiles_.open(file, std::ios::app);       // 追加历史；想每次干净记录改 std::ios::trunc
        if (!fpsFiles_.is_open())
        {
            std::cerr << "[keyboard] FPS 文件打开失败: " << file.string() << std::endl;
            show_fps_ = true;                      // 仍显示 FPS，只是不落盘
        }
        else
        {
            fps_log_open_ = true;
            show_fps_ = true;
            std::cout << "[keyboard] FPS 记录: " << file.string() << std::endl;
        }
    }

    void KeyboardHandler::close_fps_log()
    {
        if (!fps_log_open_) return;
        fpsFiles_ << "----------------------------------------\n";   // ★ 原来字符串里混进了 "<<"
        fpsFiles_.close();
        fps_log_open_ = false;
    }

    // 由采集/主线程调用：只负责把帧交给显示线程，不做任何文件/统计操作
    void KeyboardHandler::add_image(const cv::Mat& img)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        img.copyTo(bridge_);   // 深拷贝，与调用方彻底断开引用
        updated_ = true;
        c_v.notify_one();
    }

    void KeyboardHandler::process_images()
    {
        {
            std::unique_lock<std::mutex> lock(mtx_);
            c_v.wait_for(lock, std::chrono::milliseconds(100),
                         [this] { return updated_.load() || should_exit_.load() || stop_.load(); });
            if (!updated_) return;
            updated_ = false;
            std::swap(bridge_, write_);
        }
        if (write_.empty() || should_exit_ || stop_) return;

        // ★ 修复点 3 的另一半：FPS 统计移到本线程，与文件写入同线程
        if (show_fps_) get_fps();

        // record
        if (recording_)
        {
            if (!v_writer_)
            {
                v_writer_ = std::make_unique<vWriter>(
                    dir_path_ + "/video", window_name_, 4,
                    90, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                    write_.size(), write_.type());
            }
            v_writer_->video_write_in(write_);
        }
        else if (v_writer_)
        {
            v_writer_.reset();   // ★ 原来显式调 ~vWriter() 再 release()，属双重销毁风险写法
        }

        // capture & save
        if (auto_capture_ || manual_capture_)
        {
            gettimeofday(&time_, nullptr);
            const std::filesystem::path file =
                std::filesystem::path(dir_path_) / "capture" /
                (safe_name(window_name_) + "_" + std::to_string(time_.tv_sec) + "_" +
                 std::to_string(time_.tv_usec) + ".jpg");

            if (cv::imwrite(file.string(), write_))
                std::cout << window_name_ << " 成功"
                          << (auto_capture_ ? "自动采集[" : "手动采集[")
                          << window_name_ << "]: " << file.string() << std::endl;
            else
                std::cerr << window_name_ << " 采集失败: " << file.string() << std::endl;

            manual_capture_ = false;
        }

        // show fps
        if (show_fps_)
        {
            fpsText = "FPS: " + std::to_string(fps);
            cv::putText(write_, fpsText, fpsP_position, cv::FONT_HERSHEY_SIMPLEX,
                        fpsP_fontScale, fpsP_color, fpsP_thickness);
        }

        GUISequencer::show(window_name_, write_);
    }

    void KeyboardHandler::get_fps()
    {
        const auto now = std::chrono::steady_clock::now();
        const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - fps_last_).count();
        const auto gap = std::chrono::duration_cast<std::chrono::milliseconds>(now - gap_time_).count();

        if (gap >= 5)
        {
            fps_cnt++;
            gap_time_ = now;      // ★ 原来还写了 gap = 0;，改的是局部副本，无意义
        }
        if (duration > 1000)
        {
            fps = double(fps_cnt) * 1000.0 / double(duration);
            fps_cnt = 0;
            if (fps_log_open_ && fpsFiles_.is_open()) fpsFiles_ << fps << '\n';
            fps_last_ = now;
        }
    }

    KeyboardHub::KeyboardHub(std::atomic<bool>& should_exit, std::string root_dir) : should_exit_(should_exit) , root_(std::move(root_dir)) , listener_(std::make_unique<KeyboardListener>(should_exit_))
    {
        namespace fs = std::filesystem;

        std::error_code ec;
        if (!fs::is_directory(root_, ec) || ec)
            throw std::runtime_error("KeyboardHub: 输出根目录不存在或不是目录: " + root_);

        if (access(root_.c_str(), W_OK) != 0)
            throw std::runtime_error("KeyboardHub: 输出根目录不可写: " + root_);

        listener_->start();
    }
    KeyboardHub::~KeyboardHub()
    {
        if (listener_)
        {
            listener_->stop();
        }
        handlers_.clear();
    }

    std::string KeyboardHub::dir_for_(const std::string& window_name) const
    {
        return root_ + "/" + safe_name(window_name);
    }

    void KeyboardHub::add_image(const std::string& window_name, const cv::Mat& img)
    {
        if (img.empty())
        {
            return;
        }

        KeyboardHandler* h = nullptr;
        {
            std::lock_guard<std::mutex> g(handlers_mtx_);
            auto it = handlers_.find(window_name);
            if (it == handlers_.end())
            {
                it = handlers_.emplace(
                    window_name,
                    std::make_unique<KeyboardHandler>(should_exit_, window_name, dir_for_(window_name), listener_.get(), false)).first; 
            }
            h = it->second.get();
        }
        h->add_image(img);
    }
}