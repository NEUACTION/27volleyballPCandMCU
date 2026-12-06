#ifndef KITS_
#define KITS_

#include <opencv2/opencv.hpp>
#include <chrono>
#include <ctime>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

//-----------------------------------------------------------------

namespace dataKits
{
    template <typename T>
    class Ray
    {
    private:
        T* ray_;
        int size_;
        int num_;
        int idx_;
    public:
        Ray(int size = 10) : size_(size), idx_(0)
        {
           ray_ = (T*) malloc(sizeof(T) * size_);
        }
        ~Ray()
        {
            free(ray_);
        }
        void updata(const T& data)
        {
            ray_[idx_] = data;
            idx_ = (idx_ + 1) % size_;
            if(num_ < size_) num_++;
        }
        T sum()
        {
        
            T sum = 0;
            for(int i = 0; i < size_; i++)
            {
                sum += ray_[i];
            }
            return sum;
        }
        T avg()
        {
            return sum() / num_;
        }
        T update_and_avg(const T& data)
        {
            updata(data);
            return avg();
        }
    };

    template <typename T>
    class RayManager
    {
    private:
        std::map<std::string, Ray<T>> rays_;
    public:
        

    };


    template <typename T>
    class SwayDetect
    {
    private:
        int num = 0;
        struct Swaydata
        {
            T max;
            T min;
        };
        std::map<std::string, Swaydata> datanames_;
    public:
        void updata(const std::string& dataname,const T& data)
        {
            auto it = datanames_.find(dataname); 
            if(it == datanames_.end())
            {
                Swaydata n;
                n.max = data;
                n.min = data; 
                datanames_.emplace(dataname, n);
            }else
            {
                auto& i = it->second;
                if (data > i.max) i.max = data;
                else if (data < i.min) i.min = data;         
            }
        }
        void showSway()
        {
            if(datanames_.empty()) return;
            for(auto it = datanames_.begin(); it != datanames_.end(); it++)
            {
                auto name = it->first;
                auto& i = it->second;
                std::cout << name << ": " << i.max - i.min << "\n";
            }
            std::cout << std::endl;
        } 
    };
}

//------------------------------------------------------------------
enum class FileType : int
{
    Invalid = 0,
    Directory = 1,
    Yaml = 2,
    Json = 3,
    Avi = 4,
    Mp4 = 5
};
inline FileType getFileType(const std::string& path)
{
    std::error_code error;
    const std::filesystem::file_status status = std::filesystem::status(path, error);
    if (error || !std::filesystem::exists(status))
    {
        return FileType::Invalid;
    }

    if (std::filesystem::is_directory(status))
    {
        return FileType::Directory;
    }

    if (!std::filesystem::is_regular_file(status))
    {
        return FileType::Invalid;
    }

    std::string extension = std::filesystem::path(path).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });

    if (extension == ".yaml" || extension == ".yml")
    {
        return FileType::Yaml;
    }
    if (extension == ".json")
    {
        return FileType::Json;
    }
    if (extension == ".avi")
    {
        return FileType::Avi;
    }
    if (extension == ".mp4")
    {
        return FileType::Mp4;
    }

    return FileType::Invalid;
}

inline std::vector<std::string> getFilesByExtension(const std::string& folderPath, std::string extension)
{
    if (extension.empty())
    {
        return {};
    }

    if (extension.front() != '.')
    {
        extension.insert(extension.begin(), '.');
    }
    std::transform(extension.begin(), extension.end(), extension.begin(),
        [](unsigned char character) { return static_cast<char>(std::tolower(character)); });

    std::vector<std::string> files;
    for (const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator(folderPath))
    {
        if (!entry.is_regular_file())
        {
            continue;
        }

        std::string fileExtension = entry.path().extension().string();
        std::transform(fileExtension.begin(), fileExtension.end(), fileExtension.begin(),
            [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
        if (fileExtension == extension)
        {
            files.push_back(entry.path().string());
        }
    }

    std::sort(files.begin(), files.end());
    return files;
}

//----------------------------------------------------------------------------------------------
namespace timeKits
{
    using steady_clk = std::chrono::steady_clock;
    using system_clk = std::chrono::system_clock;
    using ms = std::chrono::milliseconds;
    using ns = std::chrono::nanoseconds;
    
    enum class type : int
    {
        year_to_sec,
        year,
        mon,
        day,
        hour,
        min,
        sec,
        ms,
        ns,
    };

    class FPS
    {
    private:
        uint8_t fps_cnt_;
        double_t fps_;
        steady_clk::time_point  last_update_time_ = steady_clk::now();
    public:
        double_t get_fps_()
        {
            fps_cnt_++;
            auto now_time = steady_clk::now();
            uint32_t duration = std::chrono::duration_cast<ms>(now_time - last_update_time_).count();  
            if(duration > 1000)
            {
                fps_ = fps_cnt_*1000.0/duration;
                last_update_time_ = now_time;
                fps_cnt_ = 0;
            }
            return fps_;
        }

    };

    class Timer
    {
    private:
        std::map<std::string, steady_clk::time_point> TIMs_;
    public:
        bool check_tim(std::string name, int wait_time, type t = type::ms)
        {
            auto now = steady_clk::now();
            auto it = TIMs_.find(name);
            if(it == TIMs_.end())
            {
                TIMs_[name] = now; 
                return true;
            }
            switch(t)
            {
                case type::ms:
                    if(std::chrono::duration_cast<ms>(now - it->second).count() < wait_time) return false;
                    break;
                case type::ns:
                    if(std::chrono::duration_cast<ns>(now - it->second).count() < wait_time) return false;
                    break;
                default:
                    break;
            }
            return true;
        } 
    };

   

    inline uint64_t now(type t = type::ms)
    {
        auto now = system_clk::now();
        switch (t)
        {
            case type::ms:
                return std::chrono::duration_cast<ms>(now.time_since_epoch()).count();
            case type::ns:
                return std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            default:
                return 0;
        }
    }
    inline char* now(char* time_buffer, type t = type::year_to_sec)
    {
        auto now = system_clk::now();
        std::time_t time = system_clk::to_time_t(now);
        std::tm tm_result;
        localtime_r(&time, &tm_result);
        switch (t)
        {
        case type::year:
            std::strftime(time_buffer, 100, "%Y", &tm_result);
            break;
        case type::mon:
            std::strftime(time_buffer, 100, "%m", &tm_result);
            break;
        case type::day:
            std::strftime(time_buffer, 100, "%d", &tm_result);
            break;
        case type::hour:
            std::strftime(time_buffer, 100, "%H", &tm_result);
            break;
        case type::min:
            std::strftime(time_buffer, 100, "%M", &tm_result);
            break;
        case type::sec:
            std::strftime(time_buffer, 100, "%S", &tm_result);
            break;
        case type::year_to_sec:
            std::strftime(time_buffer, 100, "%Y%m%d_%H%M%S", &tm_result);
            break;
        default:
            break;
        }
        return time_buffer;
    }
}

//---------------------------------------------------------------------------------------------------
class lineSegment
{
public:
    cv::Point2d p1, p2;
    cv::Point2d mid;
    double k;
    lineSegment() : p1(0, 0), p2(0, 0){}
    lineSegment(cv::Point2d p1_, cv::Point2d p2_) : p1(p1_), p2(p2_)
    {
        if(p2.x < p1.x)
        {
            cv::Point2d buffer = p1;
            p1 = p2;
            p2 = buffer;
        }
        mid = (p1 + p2)/2;
        k = (p1.y - p2.y)/(p1.x - p2.x); 
    }

    cv::Point2d vec() const
    {   
        return p2 - p1;
    }
    cv::Point2d evec() const
    {
        return (p2 - p1)/length();
    }

    double angle() const
    {
        return atan2(p2.y - p1.y, p2.x - p1.x) * 180/CV_PI;
    }

    double length() const
    {
        return cv::norm(p2 - p1);
    }

    double get_y(double x) const
    {
        return p1.y + (x - p1.x)*k;
    }
    double get_x(double y) const
    {
        return p1.x + (y - p1.y)/k;
    }

    double distanceDot(cv::Point2d dot)  const
    {
        if(p1 == p2) return cv::norm(p1 - dot);
        cv::Point2d ovec (dot.x - p1.x, dot.y - p1.y);
        double S = std::abs(ovec.x*(vec().y) - ovec.y*(vec().x));
        return 2*S/length();   
    }
    
    lineSegment operator+(const lineSegment& other) const
    {
        double maxl = 0;
        int maxli, maxri;
        std::vector<cv::Point2d> points{p1, p2, other.p1, other.p2};
        for(int i = 0; i < points.size(); i++)
        {
            for(int j = i + 1; j < points.size(); j++)
            {
                double dstns = norm(points[i] - points[j]);
                if(dstns > maxl)
                {
                    maxl = dstns;
                    maxli = i;
                    maxri = j; 
                }
            }
        }
        return lineSegment(points[maxli], points[maxri]);
    }
    
    bool operator==(const lineSegment& other)
    {
        if(std::abs(evec().x*other.evec().x + other.evec().y*evec().y) < 0.999 && distanceDot(other.p1) < 0.005) return true;
        return false;
    }

    //static
    static cv::Point2d intersect(const lineSegment& a,const lineSegment& b)
    {
        cv::Vec3d l1 = cv::Vec3d(a.p1.x, a.p1.y, 1).cross(cv::Vec3d(a.p2.x, a.p2.y, 1)); 
        cv::Vec3d l2 = cv::Vec3d(b.p1.x, b.p1.y, 1).cross(cv::Vec3d(b.p2.x, b.p2.y, 1)); 
        cv::Vec3d p = l1.cross(l2);
        if(std::abs(p[2]) < 1e-6) return cv::Point2d(-1, -1);
        return cv::Point2d(p[0]/p[2], p[1]/p[2]);
    }
    
    static lineSegment bisector(const lineSegment& a,const lineSegment& b)
    {
        if(std::abs(a.angle() - b.angle()) < 1e-6)
        {
            if(cv::norm(a.p1 - b.p1) < cv::norm(a.p2 - b.p2)) 
            return lineSegment((a.p1 + b.p1)/2, (a.p2 + b.p2)/2);
        
            return lineSegment((a.p1 + b.p2)/2, (a.p2 + b.p1)/2);
        }
         
        cv::Point2d p = intersect(a, b);
        cv::Point2d vec1 = a.vec()/a.length();
        cv::Point2d vec2 = b.vec()/b.length();
        if(vec1.dot(vec2) < 0) vec2 = -vec2;

        cv::Point2d vec = vec1 + vec2;
        return lineSegment(p, cv::Point2d(p.x + vec.x, p.y + vec.y));
    }
};

#endif