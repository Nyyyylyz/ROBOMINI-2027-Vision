#pragma once
#include <opencv2/opencv.hpp>
#include <optional>
#include <deque>
#include <string>

namespace dawn {
using P=cv::Point2f;
struct Camera {
    double fx,fy,cx,cy;
    cv::Matx33d K() const { return {fx,0,cx,0,fy,cy,0,0,1}; }
    static Camera sim(int w,int h) {
        const double f=w*0.5/std::tan(CV_PI/6);
        return {f,f,w*0.5,h*0.5};
    }
};
struct Target {
    P center;
    std::vector<P> lights;
    bool pending() const {return lights.size()==4;}
};
struct Pose {cv::Vec3d r,t; double rms;};
struct Result {
    std::vector<Target> targets;
    std::optional<Pose> pose;
    P pixel{};
};
struct State {double yaw=0,pitch=0,speed=12;};
struct Command {
    double yaw=0,pitch=0.18,omega=0;
    bool valid=false,ready=false;
    // Direct angular displacement to the current plate center, before prediction.
    double turnYaw=0,turnPitch=0;
};
Result detect(const cv::Mat&,const Camera&,const std::string& side);
void annotate(cv::Mat&,const Result&);
class Tracker {
    std::deque<std::pair<double,double>> history;
public:
    Command update(const Result&,const Camera&,State,double time,double delay=0.035);
};
int bench(bool video);
}
