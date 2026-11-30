// Author: 澜汐善溟渊(Hafilsave)
#include "act_camera/actCamera.hpp"

#include <memory>
#include <stdexcept>

#include "act_camera/act_usb_camera.hpp"
#include "act_camera/act_realsense_camera.hpp"

namespace act
{
    // 工厂：唯一一处需要知道具体相机类的地方
    // （放在 .cpp 里，基类头文件只需前向声明，不会和子相机头循环包含）
    std::unique_ptr<Camera> ActCamera::create_camera_(CameraType type, const std::string& cfg)
    {
        switch (type)
        {
        case CameraType::USB:
            return std::make_unique<USBCamera>(cfg);
        case CameraType::REALSENSE:
            return std::make_unique<RealsenseCamera>(cfg);
        }
        throw std::runtime_error("unsupported camera type");
    }
} // namespace act
