#pragma once
#include <opencv2/core.hpp>

namespace dawn {
constexpr int rotorSeconds=36;
cv::Mat screenTarget(double elapsed,cv::Size size);
int rotor(int argc,char** argv);
}
