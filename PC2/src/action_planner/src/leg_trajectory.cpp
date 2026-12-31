// 单次空挥参考轨迹。t 单位为秒，Revs 为电机圈数，Vel 为电机圈/秒。
// 首次查询每条轨迹时读取桌面 CSV，后续查表。实时使用前应先在非实时线程预读。
// CSV 标注仅供复核，实机使用前须核对零位、方向、传动比和限位。
#include "action_planner/leg_trajectory.hpp"
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
constexpr int kStepMs = 5;
constexpr float kRadPerRev = 3.14159265358979323846f / 3.0f; // 同 LEG_MOTOR::PI_3
using Sample = std::array<float, 8>; // 前四列 q，后四列 dq
using Trajectory = std::array<Sample, 348>;

Trajectory ReadTrajectory(const char* filename)
{
    const char* home = std::getenv("HOME");
    if (!home || !*home)
        throw std::runtime_error("未设置 HOME，无法定位桌面轨迹");
    const std::string path = std::string(home) + "/桌面/" + filename;
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("无法打开轨迹 " + path);

    Trajectory data{};
    std::string line;
    std::size_t count = 0;
    bool header = false;
    while (std::getline(file, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (!header) {
            header = line == "t_ms,q1_rad,q2_rad,q3_rad,q4_rad,dq1_rad_s,dq2_rad_s,dq3_rad_s,dq4_rad_s";
            continue;
        }
        // 表格导出时可能在采样点之间插入全空行。
        if (line.find_first_not_of(", \t") == std::string::npos)
            continue;

        std::istringstream row(line);
        row.imbue(std::locale::classic());
        const int expected = static_cast<int>(count) * kStepMs;
        const auto invalid = [&] {
            return std::runtime_error(path + " 轨迹数据异常，预期时间 " +
                                      std::to_string(expected) + " ms");
        };
        int ms;
        if (count >= data.size() || !(row >> ms) || ms != expected)
            throw invalid();
        for (float& value : data[count]) {
            char comma;
            if (!(row >> comma >> value) || comma != ',' || !std::isfinite(value))
                throw invalid();
        }
        if (!(row >> std::ws).eof())
            throw invalid();
        ++count;
    }
    if (file.bad() || count != data.size())
        throw std::runtime_error("轨迹表头或采样点数异常 " + path);
    return data;
}

float Lookup(const Trajectory& data, float t, int column)
{
    if (!std::isfinite(t))
        throw std::invalid_argument("轨迹时间必须是有限值");
    // 区间外保持端点，区间内对位置、速度各自线性插值。
    const float index = t * (1000.0f / kStepMs);
    if (index <= 0)
        return data.front()[column] / kRadPerRev;
    if (index >= data.size() - 1)
        return data.back()[column] / kRadPerRev;
    const auto i = static_cast<std::size_t>(index);
    const float a = data[i][column];
    const float b = data[i + 1][column];
    return (a + (b - a) * (index - i)) / kRadPerRev;
}

const Trajectory& Flat_0_5ms()
{
    static const Trajectory data = ReadTrajectory("flat_0_5ms.csv");
    return data;
}

const Trajectory& H2_H4_Plus7_5ms()
{
    static const Trajectory data = ReadTrajectory("H2-H4_plus7_5ms.csv");
    return data;
}

const Trajectory& H2_H4_Minus7_5ms()
{
    static const Trajectory data = ReadTrajectory("H2-H4_minus7_5ms.csv");
    return data;
}

const Trajectory& H1_H3_Plus7_5ms()
{
    static const Trajectory data = ReadTrajectory("H1-H3_plus7_5ms.csv");
    return data;
}

const Trajectory& H1_H3_Minus7_5ms()
{
    static const Trajectory data = ReadTrajectory("H1-H3_minus7_5ms.csv");
    return data;
}
} // namespace

float GetLeg1RevsByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 0); }
float GetLeg1VelByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 4); }
float GetLeg2RevsByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 1); }
float GetLeg2VelByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 5); }
float GetLeg3RevsByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 2); }
float GetLeg3VelByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 6); }
float GetLeg4RevsByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 3); }
float GetLeg4VelByFlat_0_5ms(float t) { return Lookup(Flat_0_5ms(), t, 7); }

float GetLeg1RevsByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 0); }
float GetLeg1VelByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 4); }
float GetLeg2RevsByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 1); }
float GetLeg2VelByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 5); }
float GetLeg3RevsByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 2); }
float GetLeg3VelByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 6); }
float GetLeg4RevsByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 3); }
float GetLeg4VelByH2_H4_Plus7_5ms(float t) { return Lookup(H2_H4_Plus7_5ms(), t, 7); }

float GetLeg1RevsByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 0); }
float GetLeg1VelByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 4); }
float GetLeg2RevsByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 1); }
float GetLeg2VelByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 5); }
float GetLeg3RevsByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 2); }
float GetLeg3VelByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 6); }
float GetLeg4RevsByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 3); }
float GetLeg4VelByH2_H4_Minus7_5ms(float t) { return Lookup(H2_H4_Minus7_5ms(), t, 7); }

float GetLeg1RevsByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 0); }
float GetLeg1VelByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 4); }
float GetLeg2RevsByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 1); }
float GetLeg2VelByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 5); }
float GetLeg3RevsByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 2); }
float GetLeg3VelByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 6); }
float GetLeg4RevsByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 3); }
float GetLeg4VelByH1_H3_Plus7_5ms(float t) { return Lookup(H1_H3_Plus7_5ms(), t, 7); }

float GetLeg1RevsByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 0); }
float GetLeg1VelByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 4); }
float GetLeg2RevsByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 1); }
float GetLeg2VelByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 5); }
float GetLeg3RevsByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 2); }
float GetLeg3VelByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 6); }
float GetLeg4RevsByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 3); }
float GetLeg4VelByH1_H3_Minus7_5ms(float t) { return Lookup(H1_H3_Minus7_5ms(), t, 7); }
