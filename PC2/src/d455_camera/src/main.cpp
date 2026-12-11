#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <pcl/point_cloud.h>

#include "act_camera/act_realsense_camera.hpp"
#include "record_and_buffer/keyboard.hpp"
#include "record_and_buffer/autoThread.hpp"
#include "record_and_buffer/buffer.hpp"
#include "cv_pcl/pcl_viewer.hpp"
// #include "node.hpp"  // 小灯控桥, 暂时停用
#include "tti_node.hpp"  // TTI 预测桥: pub /tti/plate_us, sub /tti/reload
#include "process.hpp"
#include "time_to_impact.hpp"


using namespace std;
using namespace cv;

atomic<bool> should_exit(false);
atomic<bool> should_pause(false);
ofstream fout("fout.txt");
ofstream fout2("fout2.txt");

const string camera_yaml_ = "src/d455_camera/config/act_camera.yaml";
const string pcl_yaml_ = "src/d455_camera/config/pcl.yaml";
const string yolo_yaml_ = "src/d455_camera/config/yolo.yaml";
const string predict_yaml_ = "src/d455_camera/config/predict.yaml";
const string data_root = "data";

act::ActCamera ac(camera_yaml_, act::CameraType::REALSENSE);
buffer::KeyboardHub kd(should_exit, data_root);
Detect dimg(yolo_yaml_);
FindCenter findcenter(pcl_yaml_);
TimeToImpact tti(predict_yaml_);
cvp::PclViewer pcl_viewer;
// std::shared_ptr<SerialSenderNode> sender_node;   // 小灯控, 暂时停用
std::shared_ptr<TtiBridgeNode> tti_node;   // TTI ROS2 桥 (pub t_plate_us / sub reload)

// 线程间数据格式及数据通道
struct Empty{};
struct YOLOData
{
    cv::Rect rect;
    uint64_t count;
};
struct DepthData
{
    cv::Mat img;
    cv::Rect rect;
    uint64_t timestamp;
    uint64_t yolo_count;   // yolo 帧号
};

buffer::DataChannel<cv::Mat> color_yolo_channel;
buffer::DataChannel<YOLOData> yolo_depth_channel;
buffer::DataChannel<DepthData> depth_point_channel;
buffer::DataChannel<CenterData> point_predict_channel;

void sigint_handler(int signum)
{
    std::cout << "SIGINT signal received, exiting..." << std::endl;
    should_exit = true;
}

cv::Mat color_fun(Empty)
{
    cv::Mat color_img;
    uint64_t now = 0;
    now = ac.update(color_img);
    kd.add_image("color_img", color_img);
    return color_img;
}

YOLOData yolo_fun(cv::Mat color_img)
{
    static uint64_t count = 0;
    YOLOData result;
    result.rect = dimg.detect(color_img);
    cv::Mat img = dimg.get_img();
    kd.add_image("yolo_img", img);
    result.count = count;
    count++;
    return result;
}

DepthData depth_fun(YOLOData data)
{
    DepthData result;
    uint64_t now = 0;
    result.timestamp = ac.as<act::RealsenseCamera>()->Update_depth(result.img);
    if (result.img.empty())
    {
        result.rect = cv::Rect();
        result.yolo_count = data.count;
        return result;
    }
    result.rect = ac.as<act::RealsenseCamera>()->Color_rect2Depth_rect(data.rect, result.img);
    result.yolo_count = data.count;
    return result;
}

DepthData depth_test_fun(Empty)
{
    DepthData result;
    result.timestamp = ac.as<act::RealsenseCamera>()->Update_depth(result.img);
    auto now = buffer::Timestamp::now();
    fout << "timestamp: " << result.timestamp << ", now: " << now << "\n";
    return result;
}

CenterData point_fun(DepthData data)
{
    CenterData result;
    result.timestamp = data.timestamp;
    const auto rect_large = FindCenter::shrink_roi(data.rect, findcenter.large_ratio());
    const rs2_intrinsics din = ac.as<act::RealsenseCamera>()->Get_depth_intrin();
    findcenter.process(data.img, rect_large, din, data.yolo_count, result.x, result.y, result.z);
    if (findcenter.fit_valid())
    {
        fout << "timestamp: " << data.timestamp << ", " << "x: " << result.x * 1000 << ", y: " << result.y * 1000 << ", z: " << result.z * 1000 << ", dist: " << sqrt(result.x * result.x + result.y * result.y + result.z * result.z) * 1000 << std::endl;
    }
    return result;
}

Empty predict_fun(CenterData data)
{
    // auto now2 = buffer::Timestamp::now();
    // tti_node->publish_plate(now2);
    if (data.x > -9000.0f && data.y > -9000.0f && data.z > -9000.0f && data.z < 2.2)
    {
        if (tti_node && tti_node->consume_reload_request())
        {
            tti.reload();   // 收到 /tti/reload = true: 重新初始化预测
            std::cerr << "[TTI] reload: predictor reinitialized" << std::endl;
        }
        const bool active = tti.predict(data);
        if (active)
        {
            if (tti_node && tti.can_output())
            {
                // std::cout << "[TTI] t_plate_us=" << tti.t_plate_us() << std::endl;
                tti_node->publish_plate(tti.t_plate_us());   // 持续发布预测击盘时刻 (Unix us)
                fout2 << data.timestamp << " " << tti.t_plate_us() << std::endl;
            }
            fout2 << "[TTI] ts=" << data.timestamp
                      << " can_output=" << tti.can_output()
                      << " tti=" << tti.tti_ms() << "ms, "
                      << "px=" << tti.land_x_mm() << "mm, py=" << tti.land_y_mm() << "mm, "
                      << "F=" << tti.last_F() << "/" << tti.last_F_crit()
                      << (tti.cubic_used() ? " (cubic)" : " (quad)") << std::endl;
            fout2.flush();

            // if (tti.can_output() && sender_node)
            // {
            //     // 冻结的预测击盘时刻(Unix us) -> 到点板子点灯
            //     sender_node->scheduleLight(tti.t_plate_us());
            //     fout2 << "[LIGHT] scheduled, t_plate_us=" << tti.t_plate_us() << std::endl;
            // }
        }
    }
    return Empty();
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    signal(SIGINT, sigint_handler);
    // sender_node = std::make_shared<SerialSenderNode>();
    // std::thread light_spin_thread([]() { rclcpp::spin(sender_node); });
    tti_node = std::make_shared<TtiBridgeNode>();
    std::thread tti_spin_thread([]() { rclcpp::spin(tti_node); });
    {
        buffer::AutoThread<Empty, cv::Mat> color_yolo_thread(nullptr, &color_yolo_channel, color_fun, should_exit, should_pause);
        buffer::AutoThread<cv::Mat, YOLOData> yolo_depth_thread(&color_yolo_channel, &yolo_depth_channel, yolo_fun, should_exit, should_pause);
        buffer::AutoThread<YOLOData, DepthData> depth_point_thread(&yolo_depth_channel, &depth_point_channel, depth_fun, should_exit, should_pause, buffer::AUTO_THREAD_MODE::NON_BLOCKING);
        buffer::AutoThread<DepthData, CenterData> point_process_thread(&depth_point_channel, &point_predict_channel, point_fun, should_exit, should_pause);
        buffer::AutoThread<CenterData, Empty> predict_thread(&point_predict_channel, nullptr, predict_fun, should_exit, should_pause);
        // 测试线已退役 (timestamp/now 并排打印, 用于 Global Time 偏移标定):
        // buffer::AutoThread<Empty, DepthData> depth_point_thread(nullptr, &depth_point_channel, depth_test_fun, should_exit, should_pause);
        while (!should_exit)
        {
            pcl_viewer.viewer_run();
            this_thread::sleep_for(chrono::milliseconds(100));
        }
    }
    rclcpp::shutdown();
    if (tti_spin_thread.joinable())
    {
        tti_spin_thread.join();
    }
    try
    {
        tti_node.reset();
    }
    catch (const std::exception& e)
    {
        std::cerr << "[TTI] node cleanup warning (ignored): " << e.what() << std::endl;
    }
    return 0;
}
