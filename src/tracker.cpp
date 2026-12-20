#include "vision.hpp"
#include <cmath>
#include <algorithm>

namespace dawn {
Command Tracker::update(const Result& r,const Camera& k,State g,double time,double delay) {
    Command cmd;
    if(!r.pose || !std::isfinite(g.yaw+g.pitch+g.speed+time) || g.speed<1) {history.clear();return cmd;}
    // Simulator only. Local axes: right, forward, up. Use the known LED plane to stabilize depth.
    constexpr double plane=1.942, plate=1.954, hub=0.928-0.495, ring=0.350;
    double cy=cos(g.yaw),sy=sin(g.yaw),cp=cos(g.pitch),sp=sin(g.pitch);
    cv::Vec3d right(cy,sy,0), forward(-sy*cp,cy*cp,sp), up(sy*sp,-cy*sp,cp);
    auto eye=forward*0.036+up*0.075;
    auto ray=forward+right*((r.pixel.x-k.cx)/k.fx)-up*((r.pixel.y-k.cy)/k.fy);
    if(ray[1]<0.5) {history.clear(); return cmd;}
    const double depth=(plane-eye[1])/ray[1];
    auto pt=eye+ray*depth;
    if(std::abs(depth-r.pose->t[2])>0.28 || std::abs(hypot(pt[0],pt[2]-hub)-ring)>0.085) {
        history.clear(); return cmd;
    }
    // The LED face is 12 mm in front of the plate center. The barrel pivots
    // about the gimbal origin, not about the displaced camera optical center.
    cmd.turnYaw=std::remainder(atan2(-pt[0],plate)-g.yaw,2*CV_PI);
    cmd.turnPitch=atan2(pt[2],hypot(pt[0],plate))-g.pitch;
    double angle=atan2(pt[2]-hub,pt[0]);
    if(!history.empty()) {
        auto [last,prev]=history.back();
        double diff=std::remainder(angle-prev,2*CV_PI);
        if(time<=last || time-last>0.2 || std::abs(diff)>0.45) history.clear();
        else angle=prev+diff;
    }
    history.emplace_back(time,angle);
    while(time-history.front().first>0.18) history.pop_front();
    // A sliding fit avoids differentiating a single noisy pixel pair.
    double sx=0,syy=0,sxx=0,sxy=0,n=double(history.size());
    for(auto [t,a]:history) {
        double x=t-time; sx+=x; syy+=a; sxx+=x*x; sxy+=x*a;
    }
    double den=n*sxx-sx*sx;
    double w=den>1e-7?(n*sxy-sx*syy)/den:0;
    cmd.omega=std::clamp(w,-2.3,2.3);
    if(std::abs(cmd.omega)<0.09) cmd.omega=0;
    double flight=0.16;
    for(int i=0;i<5;++i) {
        double a=angle+cmd.omega*(flight+delay);
        double x=ring*cos(a), z=hub+ring*sin(a);
        double distance=hypot(x,plate);
        cmd.yaw=atan2(-x,plate);
        cmd.pitch=atan2(z+4.905*flight*flight,distance);
        flight=(distance/cos(cmd.pitch)-0.120)/g.speed;
    }
    if(!std::isfinite(cmd.pitch) || cmd.pitch>CV_PI/4 || cmd.pitch< -CV_PI/18) return {};
    cmd.valid=true;
    cmd.ready=time-history.front().first>=0.10 && std::abs(w)<2.7 &&
        hypot(g.yaw-cmd.yaw,g.pitch-cmd.pitch)<0.018;
    return cmd;
}
}
