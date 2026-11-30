#pragma once

// TTI 预测桥接节点 (ROS 2):
//   pub  /tti/plate_us  std_msgs/msg/Int64  预测击盘时刻 (Unix us), active 期间每帧持续发; 0 = 尚无效
//   sub  /tti/reload    std_msgs/msg/Bool   data=true -> 下一帧触发一次 tti.reload() 重初始化预测
//
// 用法:
//   ros2 topic echo /tti/plate_us
//   ros2 topic pub -1 /tti/reload std_msgs/msg/Bool data: true    # 重新初始化预测
//   ros2 topic pub -1 /tti/reload std_msgs/msg/Bool data: false   # 无动作 (正常 predict)
#include <atomic>
#include <cstdint>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int64.hpp"

class TtiBridgeNode : public rclcpp::Node
{
public:
    TtiBridgeNode()
        : Node("tti_bridge_node")
    {
        pub_plate_ = create_publisher<std_msgs::msg::Int64>("tti/plate_us", 10);
        sub_reload_ = create_subscription<std_msgs::msg::Bool>(
            "tti/reload", 10,
            [this](std_msgs::msg::Bool::UniquePtr msg) {
                // false (0): 不动状态, predict_fun 正常进 predict
                // true  (1): 置 reload 请求, 由 predict_fun 下一帧消费一次 (边沿触发)
                if (msg->data)
                    reload_requested_.store(true);
            });
        RCLCPP_INFO(get_logger(),
                    "TtiBridgeNode ready: pub '%s' (Int64, Unix us), sub '%s' (Bool, true=reload)",
                    pub_plate_->get_topic_name(), sub_reload_->get_topic_name());
    }

    // 持续发布预测击盘时刻 (predict_fun 在 active 时逐帧调用)
    void publish_plate(uint64_t t_plate_us)
    {
        std_msgs::msg::Int64 m;
        m.data = static_cast<int64_t>(t_plate_us);
        pub_plate_->publish(m);
    }

    // 取出 reload 请求 (边沿触发: 一条 true 消息只消费一次 reload)
    bool consume_reload_request()
    {
        return reload_requested_.exchange(false);
    }

private:
    rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr pub_plate_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_reload_;
    std::atomic<bool> reload_requested_{false};
};
