#include "vision.hpp"
#include <algorithm>
#include <cmath>

namespace dawn {
namespace {
struct Bar {P c,axis; float size;};
struct Pair {int i,j; P c,axis; double span;};
double length(P p) {return std::hypot(p.x,p.y);}
std::vector<Target> classify(const cv::Mat& mask) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    std::vector<Bar> bars;
    for(const auto& pts:contours) {
        if(pts.size()<4 || cv::contourArea(pts)<16) continue;
        const auto r=cv::minAreaRect(pts);
        float a=r.size.width,b=r.size.height;
        double theta=r.angle*CV_PI/180;
        if(a<b) {std::swap(a,b); theta+=CV_PI/2;}
        if(b<2 || a<1.25*b || a>3.6*b || a>mask.cols*0.18 || cv::contourArea(pts)<0.59*a*b) continue;
        bars.push_back({r.center,P(float(cos(theta)),float(sin(theta))),a});
    }
    if(bars.size()>100) return {};
    std::vector<Pair> pairs;
    for(int i=0;i<int(bars.size());++i) for(int j=0;j<i;++j) {
        auto a=bars[i],b=bars[j];
        P delta=a.c-b.c;
        double d=length(delta),scale=(a.size+b.size)*0.5;
        if(d<1.8*scale || d>2.95*scale || std::abs(a.size-b.size)>0.36*scale) continue;
        P dir=delta*(1./d);
        if(std::abs(dir.dot(a.axis))<0.92 || std::abs(dir.dot(b.axis))<0.92) continue;
        pairs.push_back({i,j,(a.c+b.c)*0.5f,dir,d});
    }
    // Reserve four-bar crosses before assigning isolated pairs.
    std::vector<bool> used(bars.size());
    std::vector<Target> out;
    for(auto a:pairs) for(auto b:pairs) {
        if(used[a.i]||used[a.j]||used[b.i]||used[b.j] || a.i==b.i || a.i==b.j || a.j==b.i || a.j==b.j) continue;
        if(length(a.c-b.c)>0.13*a.span || std::abs(a.axis.dot(b.axis))>0.32 ||
           std::abs(a.span-b.span)>0.29*std::max(a.span,b.span)) continue;
        P c=(a.c+b.c)*0.5f;
        std::vector<P> v{bars[a.i].c,bars[a.j].c,bars[b.i].c,bars[b.j].c};
        std::sort(v.begin(),v.end(),[c](P p,P q){return atan2(p.y-c.y,p.x-c.x)<atan2(q.y-c.y,q.x-c.x);});
        out.push_back({c,v});
        used[a.i]=used[a.j]=used[b.i]=used[b.j]=true;
    }
    for(auto a:pairs) if(!used[a.i]&&!used[a.j]) {
        out.push_back({a.c,{bars[a.i].c,bars[a.j].c}});
        used[a.i]=used[a.j]=true;
    }
    return out;
}
}

Result detect(const cv::Mat& bgr,const Camera& cam,const std::string& side) {
    cv::Mat hsv,mask,other;
    cv::cvtColor(bgr,hsv,cv::COLOR_BGR2HSV);
    Result r;
    for(const std::string color:{"blue","red"}) {
        if(side!="both" && color!=side) continue;
        if(color=="blue") cv::inRange(hsv,cv::Scalar(92,90,115),cv::Scalar(133,255,255),mask);
        else {
            cv::inRange(hsv,cv::Scalar(0,95,125),cv::Scalar(13,255,255),mask);
            cv::inRange(hsv,cv::Scalar(168,95,125),cv::Scalar(179,255,255),other);
            mask|=other;
        }
        auto targets=classify(mask);
        r.targets.insert(r.targets.end(),targets.begin(),targets.end());
    }
    if(std::count_if(r.targets.begin(),r.targets.end(),[](const Target& t){return t.pending();})!=1) return r;
    for(const auto& obj:r.targets) if(obj.pending()) {
        // SDF: opposite centers are 95 mm apart. In-plane angle is modulo 90 degrees.
        constexpr double s=0.0475;
        const std::vector<cv::Point3d> world{{s,0,0},{0,s,0},{-s,0,0},{0,-s,0}};
        const std::vector<cv::Point2d> img(obj.lights.begin(),obj.lights.end());
        // A nearly frontal, pixel-quantized cross can yield a non-finite IPPE solution.
        for(auto method:{cv::SOLVEPNP_IPPE,cv::SOLVEPNP_ITERATIVE}) {
            Pose pose{};
            if(!cv::solvePnP(world,img,cam.K(),cv::noArray(),pose.r,pose.t,false,method)) continue;
            if(!cv::checkRange(pose.r) || !cv::checkRange(pose.t) || pose.t[2]<0.15 || pose.t[2]>12) continue;
            std::vector<cv::Point2d> projected;
            cv::projectPoints(world,pose.r,pose.t,cam.K(),cv::noArray(),projected);
            pose.rms=cv::norm(img,projected)/2;
            if(!std::isfinite(pose.rms) || pose.rms>2.5) continue;
            r.pose=pose;
            r.pixel=obj.center;
            break;
        }
    }
    return r;
}

void annotate(cv::Mat& frame,const Result& r) {
    for(const auto& t:r.targets) {
        auto color=t.pending()?cv::Scalar(58,235,255):cv::Scalar(149,238,91);
        int radius=cvRound(length(t.lights[0]-t.center)*1.68);
        cv::circle(frame,t.center,radius,color,2,cv::LINE_AA);
        for(P p:t.lights) cv::circle(frame,p,2,{255,255,255},-1,cv::LINE_AA);
        cv::drawMarker(frame,t.center,color,cv::MARKER_CROSS,12,2);
        cv::putText(frame,t.pending()?"PENDING":"ACTIVE",t.center+P(-34.f,float(-radius-6)),0,0.51,color,1,cv::LINE_AA);
    }
    if(r.pose) {
        auto t=r.pose->t;
        auto text=cv::format("XYZ %.3f %.3f %.3f m   LOS yaw %+.2f pitch %+.2f deg   RMS %.2f px",
            t[0],t[1],t[2],atan2(-t[0],t[2])*180/CV_PI,atan2(-t[1],hypot(t[0],t[2]))*180/CV_PI,r.pose->rms);
        double scale=std::min(0.62,frame.cols/1400.0);
        cv::putText(frame,text,{12,frame.rows-14},0,scale,{0,0,0},3,cv::LINE_AA);
        cv::putText(frame,text,{12,frame.rows-14},0,scale,{245,245,245},1,cv::LINE_AA);
    }
}
}
