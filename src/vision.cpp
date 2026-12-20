#include "vision.hpp"
#include <algorithm>
#include <cmath>

namespace dawn {
namespace {
struct Bar {P c,axis; double size,aspect;};
struct Pair {int i,j; P c,axis; double span; bool aligned;};
constexpr int minArea=16;
double length(P p) {return std::hypot(p.x,p.y);}

cv::Mat lampMask(const cv::Mat& bgr,int channel) {
    cv::Mat mask(bgr.size(),CV_8U);
    int histogram[256]{};
    for(int y=0;y<bgr.rows;++y) {
        const auto* row=bgr.ptr<cv::Vec3b>(y);
        auto* dst=mask.ptr<uchar>(y);
        for(int x=0;x<bgr.cols;++x) {
            const int primary=row[x][channel],other=row[x][2-channel],green=row[x][1];
            const int contrast=primary-other;
            dst[x]=0;
            if(contrast<50 || 5*contrast<2*primary) continue;
            if(5*(green-primary)>contrast || 5*(other-green)>2*contrast) continue;
            dst[x]=uchar(contrast);
            ++histogram[contrast];
        }
    }
    // Estimate peak contrast from at least two minimum bar areas. Ignore hot
    // pixels and suppress faint halos that join adjacent moving lights.
    int peak=255,count=0;
    for(;peak>=50;--peak) {
        count+=histogram[peak];
        if(count>=2*minArea) break;
    }
    if(count<2*minArea) return {};
    const int cutoff=std::clamp(cvRound(0.42*peak),50,105);
    cv::threshold(mask,mask,cutoff-1,255,cv::THRESH_BINARY);
    // Break thin bridges between adjacent lamps caused by motion smear.
    cv::morphologyEx(mask,mask,cv::MORPH_OPEN,cv::Mat());
    return mask;
}

std::vector<Target> classify(const cv::Mat& bgr,int channel) {
    const auto mask=lampMask(bgr,channel);
    if(mask.empty()) return {};
    std::vector<std::vector<cv::Point>> contours;
    // CCOMP promotes foreground islands inside a colored screen border to
    // roots. Its child contours are holes, not additional lights.
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask,contours,hierarchy,cv::RETR_CCOMP,cv::CHAIN_APPROX_NONE);
    std::vector<Bar> bars;
    for(size_t i=0;i<contours.size();++i) {
        if(hierarchy[i][3]>=0) continue;
        const auto& pts=contours[i];
        if(pts.size()<4) continue;
        const auto m=cv::moments(pts);
        if(m.m00<minArea) continue;
        // A clipped core can be cyan or yellow; require red/blue evidence on its rim.
        const auto rim=std::count_if(pts.begin(),pts.end(),[&](cv::Point p){
            const auto& v=bgr.at<cv::Vec3b>(p);
            return 6*(v[channel]-v[1])>=v[channel]-v[2-channel];
        });
        if(10*size_t(rim)<pts.size()) continue;

        // The principal variances of a filled rectangle are length^2/12 and
        // width^2/12. Moments are less sensitive to stray edge pixels than a box.
        const double trace=m.mu20+m.mu02, gap=std::hypot(m.mu20-m.mu02,2*m.mu11);
        const double a=std::sqrt(6*(trace+gap)/m.m00);
        const double b=std::sqrt(6*std::max(0.,trace-gap)/m.m00);
        if(b<2 || a>3.6*b || a>mask.cols*0.18 || m.m00<0.8*a*b) continue;
        P center(float(m.m10/m.m00),float(m.m01/m.m00));
        // Test brightness at the core, without trimming dim, blurred edges.
        const cv::Rect core(cvRound(center.x)-1,cvRound(center.y)-1,3,3);
        if(cv::mean(bgr(core & cv::Rect(0,0,bgr.cols,bgr.rows)))[channel]<85) continue;
        const double theta=0.5*std::atan2(2*m.mu11,m.mu20-m.mu02);
        bars.push_back({center,P(float(cos(theta)),float(sin(theta))),a,a/b});
        if(bars.size()>100) return {};
    }
    std::vector<Pair> pairs;
    for(int i=0;i<int(bars.size());++i) for(int j=0;j<i;++j) {
        auto a=bars[i],b=bars[j];
        P delta=a.c-b.c;
        double d=length(delta),scale=(a.size+b.size)*0.5;
        if(d<1.4*scale || d>2.95*scale || std::abs(a.size-b.size)>0.36*scale) continue;
        P dir=delta*(1./d);
        const bool alongA=std::abs(dir.dot(a.axis))>=0.92,alongB=std::abs(dir.dot(b.axis))>=0.92;
        // Tangential blur can make radial lamps nearly square. Their orientation
        // is unreliable; require an independently aligned pair across the same center.
        if((!alongA && a.aspect>=1.35) || (!alongB && b.aspect>=1.35)) continue;
        const bool aligned=alongA && alongB && std::min(a.aspect,b.aspect)>=1.25;
        pairs.push_back({i,j,(a.c+b.c)*0.5f,dir,d,aligned});
    }
    // Reserve four-bar crosses before assigning isolated pairs.
    std::vector<bool> used(bars.size());
    std::vector<Target> out;
    for(const auto& a:pairs) {
        if(!a.aligned || used[a.i] || used[a.j]) continue;
        for(const auto& b:pairs) {
            if(used[b.i]||used[b.j] || a.i==b.i || a.i==b.j || a.j==b.i || a.j==b.j) continue;
            if(length(a.c-b.c)>0.13*a.span || std::abs(a.axis.dot(b.axis))>0.32 ||
               std::abs(a.span-b.span)>0.29*std::max(a.span,b.span)) continue;
            P c=(a.c+b.c)*0.5f;
            std::vector<P> v{bars[a.i].c,bars[a.j].c,bars[b.i].c,bars[b.j].c};
            std::sort(v.begin(),v.end(),[c](P p,P q){return atan2(p.y-c.y,p.x-c.x)<atan2(q.y-c.y,q.x-c.x);});
            out.push_back({c,v});
            used[a.i]=used[a.j]=used[b.i]=used[b.j]=true;
            break;
        }
    }
    for(const auto& a:pairs) if(a.aligned && !used[a.i] && !used[a.j]) {
        out.push_back({a.c,{bars[a.i].c,bars[a.j].c}});
        used[a.i]=used[a.j]=true;
    }
    return out;
}

void filterByLampSpan(std::vector<Target>& targets) {
    // All plates share the 95 mm lamp spacing. Use both axes of a cross as
    // a local scale, allowing for perspective and leaving lone pairs intact.
    std::vector<double> spans;
    for(const auto& t:targets) if(t.pending()) {
        const auto& p=t.lights;
        spans.push_back(0.5*(length(p[0]-p[2])+length(p[1]-p[3])));
    }
    if(spans.empty()) return;
    targets.erase(std::remove_if(targets.begin(),targets.end(),[&](const Target& t) {
        if(t.pending()) return false;
        const double span=length(t.lights[0]-t.lights[1]);
        return std::none_of(spans.begin(),spans.end(),[&](double ref) {
            return span>=0.65*ref && span<=1.5*ref;
        });
    }),targets.end());
}
}

Result detect(const cv::Mat& bgr,const Camera& cam,const std::string& side) {
    CV_Assert(bgr.type()==CV_8UC3);
    Result r;
    for(const std::string color:{"blue","red"}) {
        if(side!="both" && color!=side) continue;
        auto targets=classify(bgr,color=="red"?2:0);
        r.targets.insert(r.targets.end(),targets.begin(),targets.end());
    }
    filterByLampSpan(r.targets);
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
    int pending=0;
    for(const auto& t:r.targets) {
        pending+=t.pending();
        auto color=t.pending()?cv::Scalar(58,235,255):cv::Scalar(149,238,91);
        int radius=cvRound(length(t.lights[0]-t.center)*1.68);
        cv::circle(frame,t.center,radius,{20,20,20},4,cv::LINE_AA);
        cv::circle(frame,t.center,radius,color,2,cv::LINE_AA);
        for(P p:t.lights) cv::circle(frame,p,2,{255,255,255},-1,cv::LINE_AA);
        cv::drawMarker(frame,t.center,color,cv::MARKER_CROSS,12,2);
        const auto label=t.pending()?"PENDING":"ACTIVE";
        const auto pos=t.center+P(-34.f,float(-radius-6));
        cv::putText(frame,label,pos,0,0.51,{0,0,0},3,cv::LINE_AA);
        cv::putText(frame,label,pos,0,0.51,color,1,cv::LINE_AA);
    }
    if(!r.pose && pending<=1) return;
    std::string text="Multiple PENDING targets  /  pose skipped";
    if(r.pose) {
        auto t=r.pose->t;
        text=cv::format("XYZ %.3f %.3f %.3f m   LOS yaw %+.2f pitch %+.2f deg   RMS %.2f px",
            t[0],t[1],t[2],atan2(-t[0],t[2])*180/CV_PI,atan2(-t[1],hypot(t[0],t[2]))*180/CV_PI,r.pose->rms);
    }
    double scale=std::min(0.62,frame.cols/1400.0);
    cv::putText(frame,text,{12,frame.rows-14},0,scale,{0,0,0},3,cv::LINE_AA);
    cv::putText(frame,text,{12,frame.rows-14},0,scale,{245,245,245},1,cv::LINE_AA);
}
}
