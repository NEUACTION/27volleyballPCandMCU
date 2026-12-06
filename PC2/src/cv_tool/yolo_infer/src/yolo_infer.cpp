// Author: 澜汐善溟渊(Hafilsave)
#include "yolo_infer/yolo_infer.hpp"


__global__ void LetterboxKernel_NCHW(
    const unsigned char* src, size_t src_step,
    float* dst,
    int src_w, int src_h,
    int dst_w, int dst_h,                        
    float ratio, int new_unpad_w, int new_unpad_h,
    float dw, float dh)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x; // 目标图 X
    int y = blockIdx.y * blockDim.y + threadIdx.y; // 目标图 Y
    
    if (x >= dst_w || y >= dst_h) return;
    // 逆映射：计算当前目标像素对应原图的哪个位置
    // 公式：(目标坐标 - 填充) / 缩放比
    float src_x_f = (x - dw) / ratio;
    float src_y_f = (y - dh) / ratio;
    // 如果计算出的原图坐标在 [0, width) 范围内，则采样，否则填充
    bool in_valid_area = (src_x_f >= 0 && src_x_f < src_w && 
                          src_y_f >= 0 && src_y_f < src_h);
    
    // 采样 (最近邻插值)
    int src_x = static_cast<int>(src_x_f + 0.5f); // +0.5f 截断相当于 round
    int src_y = static_cast<int>(src_y_f + 0.5f);
    
    // 防止 +0.5f 导致的越界
    if (src_x >= src_w) src_x = src_w - 1;
    if (src_y >= src_h) src_y = src_h - 1;
    if (src_x < 0) src_x = 0;
    if (src_y < 0) src_y = 0;

    // 写入数据 (NCHW + BGR->RGB + Normalize)
    // 目标索引：Channel * (H*W) + Y * W + X
    int base_idx = y * dst_w + x;
    
    // 这里的 channels 硬编码为 3，因为 YOLO 都是 3 通道
    // 通道 0 (R)
    int idx_r = 0 * (dst_h * dst_w) + base_idx;
    // 通道 1 (G)
    int idx_g = 1 * (dst_h * dst_w) + base_idx;
    // 通道 2 (B)
    int idx_b = 2 * (dst_h * dst_w) + base_idx;

    if (in_valid_area)
    {
        // 读取 BGR
        const unsigned char* src_ptr = src + src_y * src_step + src_x * 3;
        unsigned char b = src_ptr[0];
        unsigned char g = src_ptr[1];
        unsigned char r = src_ptr[2];
        
        // 写入 RGB 并归一化
        dst[idx_r] = r / 255.0f;
        dst[idx_g] = g / 255.0f;
        dst[idx_b] = b / 255.0f;
    }
    else
    {
        // 填充区域
        dst[idx_r] = 114.0f / 255.0f;
        dst[idx_g] = 114.0f / 255.0f;
        dst[idx_b] = 114.0f / 255.0f;
    }
}

namespace yolo_infer
{
    // -----------------类管理函数-----------------
    YOLO::YOLO(const std::string& config_path) : 
        stream_(nullptr),
        gLogger_(nvinfer1::ILogger::Severity::kINFO),
        num_bindings_(0),
        num_inputs_(0),
        num_outputs_(0)
    {
        // 读取配置文件
        read_config_file_(config_path);
        // 加载 TensorRT 引擎
        std::vector<char> trtModelStream;
        {
            std::ifstream file(engine_path_, std::ios::binary | std::ios::ate);
            if(!file.is_open()) throw std::runtime_error("无法打开模型文件 : " + engine_path_);
            file.seekg(0, std::ios::end);
            auto size = file.tellg();
            if(size == 0) throw std::runtime_error("模型文件为空 : " + engine_path_);
            file.seekg(0, std::ios::beg);
            trtModelStream.resize(size);
            if(!file.read(trtModelStream.data(), size))
            {
                throw std::runtime_error("读取模型文件失败 : " + engine_path_);
            }
        }
        // Tensor
        try
        {
            initLibNvInferPlugins(&gLogger_, "");
            this->runtime_ = std::unique_ptr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(this->gLogger_));
            if(!this->runtime_) throw std::runtime_error("创建TensorRT Runtime失败");
            this->engine_.reset(this->runtime_->deserializeCudaEngine(trtModelStream.data(), trtModelStream.size()));
            if(!this->engine_) throw std::runtime_error("反序列化TensorRT引擎失败");
            this->context_.reset(this->engine_->createExecutionContext());
            if(!this->context_) throw std::runtime_error("创建TensorRT Execution Context失败");
            CUDA_CHECK(cudaStreamCreate(&this->stream_));
            this->num_bindings_ = this->engine_->getNbIOTensors();
            collectBindingInfo_();
            make_pipe_();
        }
        catch(const std::exception& e)
        {
            clean_();
            throw;
        }
    }

    YOLO::~YOLO()
    {
        clean_();
    }

    void YOLO::read_config_file_(const std::string& config_path)
    {
        if(!cv::utils::fs::exists(config_path))
        {
            throw std::runtime_error("YOLO配置文件不存在 : " + config_path);
        }
        cv::FileStorage fs(config_path, cv::FileStorage::READ);
        if(!fs.isOpened())
        {
            throw std::runtime_error("YOLO配置文件打开失败 : " + config_path + ", 请检查文件格式！");
        }
        std::cout << "正在读取YOLO配置文件 : " << config_path << std::endl;
    
        fs["engine_path"] >> engine_path_;
        if(engine_path_.empty())
        {
            fs.release();
            throw std::runtime_error("YOLO配置文件中缺少engine_path!");
        }
        if(fs["conf_threshold"].isNone())
        {
            conf_thresh_ = 0.5F;
            std::cout << "YOLO配置文件中缺少conf_threshold, 已设置为默认值 : " << conf_thresh_ << std::endl;
        }
        else
        {
            fs["conf_threshold"] >> conf_thresh_;
        }
        if(fs["iou_threshold"].isNone())
        {
            iou_thresh_ = 0.5F;
            std::cout << "YOLO配置文件中缺少iou_threshold, 已设置为默认值 : " << iou_thresh_ << std::endl;
        }
        else
        {
            fs["iou_threshold"] >> iou_thresh_;
        }
        if(fs["num_labels"].isNone())
        {
            num_labels_ = 1;
            std::cout << "YOLO配置文件中缺少num_labels, 已设置为默认值 : " << num_labels_ << std::endl;
        }
        else
        {
            fs["num_labels"] >> num_labels_;
        }
        if(fs["topk"].isNone())
        {
            topk_ = 100;
            std::cout << "YOLO配置文件中缺少topk, 已设置为默认值 : " << topk_ << std::endl;
        }
        else
        {
            fs["topk"] >> topk_;
        }
        if(fs["input_width"].isNone())
        {
            input_width_ = 640;
            std::cout << "YOLO配置文件中缺少input_width, 已设置为默认值 : " << input_width_ << std::endl;
        }
        else
        {
            fs["input_width"] >> input_width_;
        }
        if(fs["input_height"].isNone())
        {
            input_height_ = 640;
            std::cout << "YOLO配置文件中缺少input_height, 已设置为默认值 : " << input_height_ << std::endl;
        }
        else
        {
            fs["input_height"] >> input_height_;
        }
        if(fs["class_names"].isNone())
        {
            class_names_.clear();
            for(size_t i = 0; i < static_cast<size_t>(num_labels_); ++i)
            {
                class_names_.push_back(std::to_string(i));
            }
            std::cout << "YOLO配置文件中缺少class_names, 已设置为默认值 : ";
            for(const auto& name : class_names_)
            {
                std::cout << name << " ";
            }
            std::cout << std::endl;
        }
        else
        {
            class_names_.clear();
            for(size_t i = 0; i < fs["class_names"].size(); ++i)
            {
                class_names_.push_back(std::string(fs["class_names"][i]));
            }
        }
        if(fs["colors"].isNone())
        {
            colors_.clear();
            cv::RNG rng(12345); // 随机数生成器，用于生成随机颜色，种子固定，保证每次运行颜色一致
            for(size_t i = 0; i < class_names_.size(); ++i)
            {
                colors_.push_back({
                    static_cast<unsigned int>(rng.uniform(0, 255)),
                    static_cast<unsigned int>(rng.uniform(0, 255)),
                    static_cast<unsigned int>(rng.uniform(0, 255))
                });
                std::cout << "YOLO配置文件中缺少colors, 已根据类别数量( " << class_names_.size() << " )随机生成颜色" << std::endl;
            }
        }
        else
        {
            for(size_t i = 0; i < fs["colors"].size(); ++i)
            {
                if (fs["colors"][i].size() != 3)
                {
                    std::cerr << "警告：YOLO的yaml配置文件中colors第 " << i << " 个颜色分量数量不是3，已跳过" << std::endl;
                    continue;
                }
                std::vector<unsigned int> color;
                for(size_t j = 0; j < fs["colors"][i].size(); ++j)
                {
                    color.push_back(static_cast<unsigned int>(static_cast<int>(fs["colors"][i][j])));
                }
                colors_.push_back(color);
            }
        }
        fs.release();
        std::cout << "YOLO配置文件读取完成 : " << config_path << std::endl;
    }

    void YOLO::collectBindingInfo_()
    {
        for(int i = 0; i < this->num_bindings_; i++)
        {
            yolo_infer::det::Binding binding;
            const char* name = this->engine_->getIOTensorName(i);
            nvinfer1::DataType dtype = this->engine_->getTensorDataType(name);
            binding.name = name;
            binding.dsize = type_to_size(dtype);
            nvinfer1::TensorIOMode ioMode = this->engine_->getTensorIOMode(name);
            bool isInput = (ioMode == nvinfer1::TensorIOMode::kINPUT);
            
            if(isInput)
            {
                this->num_inputs_++;
                nvinfer1::Dims dims = this->engine_->getTensorShape(name);
                binding.dims = dims;
                binding.size = get_size_by_dims(dims);
                this->input_bindings_.push_back(binding);
                this->context_->setInputShape(name, dims);
            }
            else
            {
                nvinfer1::Dims dims = this->context_->getTensorShape(name);
                binding.dims = dims;
                binding.size = get_size_by_dims(dims);
                this->output_bindings_.push_back(binding);
                this->num_outputs_++;
            }
        }
    }

    void YOLO::clean_()
    {
        if(this->stream_)
        {
            cudaStreamDestroy(this->stream_);
            this->stream_ = nullptr;
        }
        for(auto& ptr : this->device_ptrs_)
        {
            if(ptr)
            {
                cudaFree(ptr);
                ptr = nullptr;
            }
        }
        for(auto& ptr : this->host_ptrs_)
        {
            if(ptr)
            {
                cudaFreeHost(ptr);
                ptr = nullptr;
            }
        }
        this->device_ptrs_.clear();
        this->host_ptrs_.clear();
        this->input_bindings_.clear();
        this->output_bindings_.clear(); 
    }

    void YOLO::make_pipe_()
    {
        // 为输入分配显存
        for(auto& bindings : this->input_bindings_)
        {
            void* d_ptr = nullptr;
            CUDA_CHECK(cudaMalloc(&d_ptr, bindings.size * bindings.dsize));
            this->device_ptrs_.push_back(d_ptr);
        }

        // 为输出分配显存 & host内存
        for(auto& bindings : this->output_bindings_) 
        {
            void * d_ptr = nullptr, *h_ptr = nullptr;
            size_t size = bindings.size * bindings.dsize;
            CUDA_CHECK(cudaMalloc(&d_ptr, size));
            CUDA_CHECK(cudaHostAlloc(&h_ptr, size, cudaHostAllocDefault));
            this->device_ptrs_.push_back(d_ptr);
            this->host_ptrs_.push_back(h_ptr);
        }

        // Warmup
        for(int i = 0; i < 10; i++)
        {
            // 输入buffer清零
            for(int in_idx = 0; in_idx < this->num_inputs_; in_idx++)
            {
                auto& in_binding = this->input_bindings_[in_idx];
                size_t bytes = in_binding.size * in_binding.dsize;
                CUDA_CHECK(cudaMemsetAsync(this->device_ptrs_[in_idx], 0, bytes, this->stream_));
            }
            this->infer_();
        }
        std::cout << "模型预热 10 次" << std::endl;
    }

    // -----------------接口函数-----------------
    void YOLO::detect(const cv::Mat& inputImage)
    {
        this->objs_.clear();
        this->preprocess_(inputImage);
        this->infer_();
        this->postprocess_(this->objs_);
        this->drawRect_(inputImage, this->result_, this->objs_);
    }

    void YOLO::detect(const cv::cuda::GpuMat& inputImage)
    {
        this->objs_.clear();
        this->preprocess_gpu_(inputImage);
        this->infer_();
        this->postprocess_(this->objs_);
    }

    // -----------------类内工具函数-----------------
    void YOLO::preprocess_(const cv::Mat& inputImage)
    {
        cv::Mat nchw; //  用以存储转换后的图像
        auto& in_binding = this->input_bindings_[0];
        auto width = in_binding.dims.d[3];
        auto height = in_binding.dims.d[2];
        cv::Size size{static_cast<int>(width), static_cast<int>(height)};
        this->letterbox_(inputImage, nchw, size);
        const char* input_name = this->engine_->getIOTensorName(0);
        this->context_->setInputShape(input_name, nvinfer1::Dims4(1, 3, size.height, size.width));
        size_t bytes = nchw.total() * nchw.elemSize();
        CUDA_CHECK(cudaMemcpyAsync(this->device_ptrs_[0], nchw.ptr<float>(), bytes, cudaMemcpyHostToDevice, this->stream_));
        this->preprocessed_image_.release();
    }

    void YOLO::preprocess_gpu_(const cv::cuda::GpuMat& inputImage)
    {
        auto& in_binding = this->input_bindings_[0];
        auto width = in_binding.dims.d[3];
        auto height = in_binding.dims.d[2];
        cv::Size size{static_cast<int>(width), static_cast<int>(height)};
        // 分配内存
        nvinfer1::Dims input_dims = in_binding.dims;
        int channels = input_dims.d[1];
        int img_height = input_dims.d[2];
        int img_width = input_dims.d[3];
        if (preprocessed_image_.empty() || preprocessed_image_.rows != channels * img_height || preprocessed_image_.cols != img_width || preprocessed_image_.type() != CV_32F)
        {
            preprocessed_image_.create(channels * img_height, img_width, CV_32F);
        }

        float ratio, dw, dh;
        this->letterbox_gpu_(inputImage, preprocessed_image_, ratio, dw, dh);
        this->context_->setInputTensorAddress(this->input_bindings_[0].name.c_str(), this->preprocessed_image_.ptr<float>());
        const char* input_name = this->engine_->getIOTensorName(0);
        this->context_->setInputShape(input_name, nvinfer1::Dims4(1, 3, size.height, size.width));
        // 从NCHW重新排列为HWC用于显示
        cv::Mat temp;
        this->preprocessed_image_.download(temp);
        cv::Mat debug_img(img_height, img_width, CV_32FC3);
        const float* nchw_data = temp.ptr<float>();
        
        for (int y = 0; y < img_height; ++y)
        {
            for (int x = 0; x < img_width; ++x) 
            {
                cv::Vec3f& pixel = debug_img.at<cv::Vec3f>(y, x);
                for (int c = 0; c < channels; ++c)
                {
                    // NCHW索引: c * (height * width) + y * width + x
                    int nchw_idx = c * img_height * img_width + y * img_width + x;
                    // 转换回0-255范围并交换通道 (RGB -> BGR for display)
                    int display_c = (c == 0) ? 2 : (c == 2) ? 0 : 1;
                    pixel[display_c] = nchw_data[nchw_idx] * 255.0f;
                }
            }
        }
        
        cv::Mat debug_uint8;
        debug_img.convertTo(debug_uint8, CV_8U);
        // cv::namedWindow("P", cv::WINDOW_NORMAL);
        // cv::imshow("P", debug_uint8);
        // cv::waitKey(1);
    }

    void YOLO::infer_()
    {
        // 设置输入张量地址
        void* input_ptr = nullptr;
        if(!this->preprocessed_image_.empty())
        {
            input_ptr = static_cast<void*>(this->preprocessed_image_.ptr<float>());
        }
        else
        {
            input_ptr = this->device_ptrs_[0];
        }
        const std::string& input_name = this->input_bindings_[0].name;
        this->context_->setInputTensorAddress(input_name.c_str(), input_ptr);

        // 设置输出张量地址
        for(int i = 0; i < this->num_outputs_; i++)
        {
            const std::string& name = this->output_bindings_[i].name;
            void* ptr = this->device_ptrs_[i + this->num_inputs_]; // 输出的GPU地址
            this->context_->setOutputTensorAddress(name.c_str(), ptr);
        }
        // 执行推理
        if(!this->context_->enqueueV3(this->stream_))
        {
            std::cerr << "推理执行失败" << std::endl;
            return;
        }
        // 异步拷贝输出数据到CPU
        for(int i = 0; i < this->num_outputs_; i++)
        {
            size_t osize = this->output_bindings_[i].size * this->output_bindings_[i].dsize;
            void* dst_host = this->host_ptrs_[i]; // 输出的CPU地址
            void* src_dev = this->device_ptrs_[i + this->num_inputs_]; // 输出的GPU地址
            CUDA_CHECK(cudaMemcpyAsync(dst_host, src_dev, osize, cudaMemcpyDeviceToHost, this->stream_));
        }
        CUDA_CHECK(cudaStreamSynchronize(this->stream_));
    }

    void YOLO::postprocess_(std::vector<yolo_infer::det::Object>& objs)
    {
        std::vector<cv::Rect> bboxes;
        std::vector<float> scores;
        std::vector<int> labels;
        std::vector<int> indices;
        auto num_channels = this->output_bindings_[0].dims.d[1]; 
        auto num_anchors  = this->output_bindings_[0].dims.d[2]; // 输出维度和锚框数量
        float dw = this->pparam_.dw;
        float dh = this->pparam_.dh;
        float w  = this->pparam_.width;
        float h  = this->pparam_.height;
        float r  = this->pparam_.ratio; // 反归一化比例
        float* ptr = static_cast<float*>(this->host_ptrs_[0]);
        cv::Mat output(num_channels, num_anchors, CV_32F, ptr);
        output = output.t();

        for(int i = 0; i < num_anchors; ++i)
        {
            auto row_ptr    = output.ptr<float>(i);
            float x_center  = row_ptr[0] - dw;
            float y_center  = row_ptr[1] - dh;
            float box_w     = row_ptr[2];
            float box_h     = row_ptr[3];
            float* scores_ptr = row_ptr + 4;
            float* max_s_ptr  = std::max_element(scores_ptr, scores_ptr + this->num_labels_);
            float score       = *max_s_ptr;
            if (score < this->conf_thresh_) continue;
            int label = (int)(max_s_ptr - scores_ptr);
            float x0 = clamp((x_center - 0.5f * box_w) * r, 0.f, w);
            float y0 = clamp((y_center - 0.5f * box_h) * r, 0.f, h);
            float x1 = clamp((x_center + 0.5f * box_w) * r, 0.f, w);
            float y1 = clamp((y_center + 0.5f * box_h) * r, 0.f, h);
            cv::Rect bbox;
            bbox.x = x0;
            bbox.y = y0;
            bbox.width = x1 - x0;
            bbox.height = y1 - y0;
            bboxes.push_back(bbox);
            scores.push_back(score);
            labels.push_back(label);
        }

        cv::dnn::NMSBoxes(bboxes, scores, this->conf_thresh_, this->iou_thresh_, indices);
        int cnt = 0; // 检测到的目标数量
        for(int idx : indices)
        {
            if(cnt >= this->topk_) break;
            yolo_infer::det::Object obj;
            obj.rect = bboxes[idx];
            obj.prob = scores[idx];
            obj.label = labels[idx];
            objs.push_back(obj);
            cnt++;
        }
        sort(objs.begin(), objs.end(), YOLO::Compition_);
    }

    void YOLO::drawRect_(const cv::Mat& inputImage, cv::Mat& res, const std::vector<yolo_infer::det::Object>& objs)
    {
        res = inputImage.clone();
        if(objs.size())
        {
            auto obj = objs.at(0);
            auto color_1 = colors_[0][0];
            auto color_2 = colors_[0][1];
            auto color_3 = colors_[0][2];
            cv::Scalar color = cv::Scalar(color_1, color_2, color_3);
            cv::rectangle(res, obj.rect, color, 2);
            char text[256];
            sprintf(text, "%s: %.1f", this->class_names_[0].c_str(), obj.prob * 100);
            int baseLine = 0;
            cv::Size label_size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseLine);
            int x = static_cast<int>(obj.rect.x);
            int y = static_cast<int>(obj.rect.y + 1);
            if(y > res.rows) y = res.rows - 1;
            cv::rectangle(res, cv::Rect(x, y, label_size.width, label_size.height + baseLine), {0, 0, 255}, -1);
            cv::putText(res, text, cv::Point(x, y + label_size.height), cv::FONT_HERSHEY_SIMPLEX, 0.4, {255, 255, 255}, 1);
        }
    }

    void YOLO::letterbox_(const cv::Mat& inputImage, cv::Mat& outputImage, cv::Size& size)
    {
        const float inp_h  = size.height;
        const float inp_w  = size.width;
        float height = inputImage.rows;
        float width  = inputImage.cols;

        float r = std::min(inp_h / height, inp_w / width);
        int padw = std::round(width * r);
        int padh = std::round(height * r);

        cv::Mat tmp;
        if((int)width != padw || (int)height != padh)
        {
            cv::resize(inputImage, tmp, cv::Size(padw, padh));
        }
        else
        {
            tmp = inputImage.clone();
        }
        float dw = inp_w - padw;
        float dh = inp_h - padh;
        dw /= 2.0f;
        dh /= 2.0f;
        int top    = int(std::round(dh - 0.1f));
        int bottom = int(std::round(dh + 0.1f));
        int left   = int(std::round(dw - 0.1f));
        int right  = int(std::round(dw + 0.1f));
        cv::copyMakeBorder(tmp, tmp, top, bottom, left, right, cv::BORDER_CONSTANT, {114, 114, 114});
        cv::dnn::blobFromImage(tmp, outputImage, 1 / 255.f, cv::Size(), cv::Scalar(0, 0, 0), true, false, CV_32F);
        this->pparam_.ratio  = 1 / r;
        this->pparam_.dw     = dw;
        this->pparam_.dh     = dh;
        this->pparam_.height = height;
        this->pparam_.width  = width;    
    }

    void YOLO::letterbox_gpu_(const cv::cuda::GpuMat& inputImage, cv::cuda::GpuMat& outputImage, float& ratio, float& dw, float& dh)
    {
        float height = inputImage.rows;
        float width  = inputImage.cols;

        auto& in_binding = this->input_bindings_[0];
        int target_width = in_binding.dims.d[3];
        int target_height = in_binding.dims.d[2];

        ratio = std::min(static_cast<float>(target_height) / height, static_cast<float>(target_width) / width); // ratio < 1
        int new_unpad_w = static_cast<int>(std::round(width * ratio));
        int new_unpad_h = static_cast<int>(std::round(height * ratio));
        float pad_w = target_width - new_unpad_w;
        float pad_h = target_height - new_unpad_h;
        dw = pad_w / 2.0f;
        dh = pad_h / 2.0f;
        int channels = 3;
        if(outputImage.empty() || outputImage.rows != channels * target_height || outputImage.cols != target_width || outputImage.type() != CV_32F)
        {
            outputImage.create(channels * target_height, target_width, CV_32F);
        }
        dim3 blockDim(16, 16);
        dim3 gridDim((target_width + blockDim.x - 1) / blockDim.x, (target_height + blockDim.y - 1) / blockDim.y);
        
        LetterboxKernel_NCHW<<<gridDim, blockDim, 0, this->stream_>>>(
            inputImage.ptr<unsigned char>(), inputImage.step,
            outputImage.ptr<float>(),
            static_cast<int>(width), static_cast<int>(height),
            target_width, target_height,
            ratio, new_unpad_w, new_unpad_h,
            dw, dh
        );

        cudaError_t err = cudaGetLastError();
        if(err != cudaSuccess)
        {
            std::cerr << "CUDA Kernel 启动失败: " << cudaGetErrorString(err) << std::endl;
            throw std::runtime_error("CUDA Kernel 启动失败: " + std::string(cudaGetErrorString(err)));
        }

        this->pparam_.ratio = 1.0f / ratio;
        this->pparam_.dw = dw;
        this->pparam_.dh = dh;
        this->pparam_.width = width;
        this->pparam_.height = height;
    }
}
