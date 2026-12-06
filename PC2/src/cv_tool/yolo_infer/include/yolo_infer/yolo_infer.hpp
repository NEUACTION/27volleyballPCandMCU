// Author: 澜汐善溟渊(Hafilsave)
#ifndef YOLO_INFER_HPP_
#define YOLO_INFER_HPP_

#include <atomic>
#include <cstring>
#include <device_launch_parameters.h>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
#include <cuda_runtime.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core/cuda.hpp>
#include <opencv2/cudaarithm.hpp>
#include <opencv2/core/utils/filesystem.hpp>
#include <NvInfer.h>
#include <NvInferPlugin.h>
#include "yolo_infer_common.hpp"

namespace yolo_infer
{
    class YOLO
    {
    public:
        explicit YOLO(const std::string& config_path);
        ~YOLO();
        YOLO(const YOLO&) = delete;
        YOLO& operator=(const YOLO&) = delete;
        void detect(const cv::Mat& inputImage);
        void detect(const cv::cuda::GpuMat& inputImage);
        std::vector<yolo_infer::det::Object> getObjects() const { return objs_; }
        cv::Rect getRect() const
        {
            cv::Rect result = cv::Rect();
            if (objs_.empty())
            {
                return result;
            }
            result = objs_[0].rect;
            return result;
        }
        float getProb() const
        {
            float result = 0.0;
            if (objs_.empty())
            {
                return result;
            }
            result = objs_[0].prob;
            return result;
        }
        cv::Mat getResultImage() const { return result_; }
    private:
        // 内部处理函数
        void read_config_file_(const std::string& config_path);
        void clean_();
        void collectBindingInfo_();
        void infer_();
        void make_pipe_();
        void preprocess_(const cv::Mat& inputImage);
        void preprocess_gpu_(const cv::cuda::GpuMat& inputImage);
        void postprocess_(std::vector<yolo_infer::det::Object>& objs);
        void drawRect_(const cv::Mat& inputImage, cv::Mat& res, const std::vector<yolo_infer::det::Object>& objs);
        // 置信度排序
        static bool Compition_(const yolo_infer::det::Object& a, const yolo_infer::det::Object& b) { return a.prob > b.prob; };
        void letterbox_(const cv::Mat& inputImage, cv::Mat& outputImage, cv::Size& size);
        void letterbox_gpu_(const cv::cuda::GpuMat& inputImage, cv::cuda::GpuMat& outputImage, float& ratio, float& dw, float& dh);

        // 成员变量
        cv::Mat result_; // 可视化结果
        cv::cuda::GpuMat preprocessed_image_;
        std::vector<yolo_infer::det::Object> objs_; // 后处理结果，其中坐标为tlwh，相对于原始图像的坐标
        yolo_infer::det::PreParam pparam_; // 预处理参数
        // 配置文件参数
        std::string engine_path_; // 推理引擎路径
        float conf_thresh_; // 置信度阈值
        float iou_thresh_; // IOU阈值
        int topk_; // 每个网格最多保留的框数量
        int input_width_; // 输入宽度
        int input_height_; // 输入高度
        int num_labels_; // 类别数量
        std::vector<std::string> class_names_; // 类别名称列表
        std::vector<std::vector<unsigned int>> colors_; // 类别框颜色

        // Tensor和cuda相关
        cudaStream_t stream_ = nullptr; // CUDA流，用于异步推理
        Logger gLogger_{nvinfer1::ILogger::Severity::kERROR};  // TensorRT日志记录器
        int num_bindings_; // 绑定的输入输出数量mm
        int num_inputs_; // 输入数量
        int num_outputs_; // 输出数量
        std::vector<yolo_infer::det::Binding> input_bindings_; // 输入绑定
        std::vector<yolo_infer::det::Binding> output_bindings_; // 输出绑定
        std::vector<void*> device_ptrs_; // 设备指针
        std::vector<void*> host_ptrs_; // 主机指针
        cv::cuda::GpuMat nchw_; // 输入图像的NCHW格式

        std::unique_ptr<nvinfer1::ICudaEngine> engine_;  // TensorRT推理引擎
        std::unique_ptr<nvinfer1::IRuntime> runtime_; // 负责反序列化和创建引擎
        std::unique_ptr<nvinfer1::IExecutionContext> context_; // 执行推理上下文环境
    };
}

#endif  // YOLO_INFER_HPP_
