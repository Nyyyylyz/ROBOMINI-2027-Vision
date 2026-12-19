#pragma once
#include "vision.hpp"
#include <array>
#include <iosfwd>

namespace field {
constexpr int width=1440, height=864;
constexpr int fps=30;
struct Snapshot {
    int frame{}, seed{}, red{}, practice{}, mode{}, fire{}, done{}, score{}, shots{};
    dawn::State state;
    double remaining{}, flight{};
    int event{};
    double ix{}, iz{}, offset{};
    std::array<int,4> hits{};
    std::array<double,5> angle{};
    std::array<int,5> lights{};
};
std::istream& operator>>(std::istream&, Snapshot&);
cv::Mat dashboard(const Snapshot&, const cv::Mat&, const dawn::Result&, const dawn::Command&, bool paused);
int controlAt(int x,int y);
}
