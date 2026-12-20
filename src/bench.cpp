#include "vision.hpp"
#include <iostream>
#include <fstream>
#include <algorithm>

namespace dawn {
namespace {
using V=cv::Vec3d;
constexpr int W=1280,H=720;
const Camera cam=Camera::sim(W,H);
const char* names[]={"FIXED","RANDOM FIXED","SMALL","BIG"};
double angle(int m,int i,double t) {
    double base=0.393+i*2*CV_PI/5;
    if(m==2) return base-CV_PI*t/3;
    if(m==3) return base+1.19*t+0.9/1.95*(1-cos(1.95*t));
    return base;
}
V location(double a) {return {0.35*cos(a),1.942,0.433+0.35*sin(a)};}
V optical(V p,State g) {
    double x=cos(g.yaw)*p[0]+sin(g.yaw)*p[1], y=-sin(g.yaw)*p[0]+cos(g.yaw)*p[1];
    return {x, y*sin(g.pitch)-p[2]*cos(g.pitch)+0.075, y*cos(g.pitch)+p[2]*sin(g.pitch)-0.036};
}
P uv(V p,State g) {
    auto q=optical(p,g);
    return {float(cam.cx+cam.fx*q[0]/q[2]),float(cam.cy+cam.fy*q[1]/q[2])};
}
cv::Mat render(int m,double t,State g,int pending,int activated,bool red) {
    cv::Mat image(H,W,CV_8UC3,cv::Scalar(36,32,29));
    for(int x=0;x<W;x+=64) cv::line(image,{x,0},{x,H},{43,39,35});
    for(int y=0;y<H;y+=64) cv::line(image,{0,y},{W,y},{43,39,35});
    auto hub=uv({0,1.942,0.433},g);
    for(int i=0;i<5;++i) cv::line(image,hub,uv(location(angle(m,i,t)),g),{76,70,65},17,cv::LINE_AA);
    cv::circle(image,hub,28,{105,99,89},-1,cv::LINE_AA);
    cv::circle(image,hub,17,{46,40,36},-1,cv::LINE_AA);
    for(int i=0;i<5;++i) {
        double a=angle(m,i,t);
        V center=location(a);
        cv::circle(image,uv(center,g),56,{93,86,79},-1,cv::LINE_AA);
        cv::circle(image,uv(center,g),54,{49,44,40},-1,cv::LINE_AA);
        for(int j=0;j<4;++j) {
            double b=a+j*CV_PI/2;
            V dir(cos(b),0,sin(b)),normal(-sin(b),0,cos(b));
            V c=center+0.0475*dir;
            std::vector<cv::Point> poly;
            for(int u:{-1,1}) for(int v:{-u,u}) poly.emplace_back(uv(c+0.0205*u*dir+0.010*v*normal,g));
            bool on=i==pending || pending==-2 || ((activated&(1<<i)) && j%2);
            cv::Scalar color=red?cv::Scalar(32,46,255):cv::Scalar(255,102,6);
            cv::fillConvexPoly(image,poly,on?color:cv::Scalar(28,23,20),cv::LINE_AA);
        }
    }
    cv::GaussianBlur(image,image,{3,3},0.7);
    return image;
}
// Independent test fixture: the controller receives pixels, not target IDs or ground truth.
bool loopTest(int m) {
    State g{}; Tracker tracker;
    const int order[]={1,3,0,4,2};
    int hits=0,shots=0,active=0;
    double next=0,impact=-1,miss=0,worst=0;
    for(int f=0;f<450 && hits<5;++f) {
        double t=f/30.;
        if(impact>=0 && t>=impact) {
            if(miss<0.075) {active|=1<<order[hits];++hits;}
            impact=-1;
            if(hits==5) break;
        }
        int target=order[hits];
        auto im=render(m,t,g,target,active,m%2);
        auto r=detect(im,cam,m%2?"red":"blue");
        auto c=tracker.update(r,cam,g,t);
        if(c.ready && t>=next) {
            double range=1.954/(cos(g.pitch)*cos(g.yaw));
            double dt=(range-0.120)/g.speed;
            impact=t+dt;
            V p=location(angle(m,target,impact));
            miss=hypot(p[0]+1.954*tan(g.yaw),p[2]-range*sin(g.pitch)+4.905*dt*dt);
            next=t+0.42; ++shots; worst=std::max(worst,miss);
        }
        g.yaw+=std::clamp(c.yaw-g.yaw,-0.095,0.095);
        g.pitch+=std::clamp(c.pitch-g.pitch,-0.065,0.065);
    }
    std::cout<<names[m]<<" local_loop hits="<<hits<<" trials="<<shots<<" max_offset_mm="<<worst*1000<<'\n';
    return hits==5;
}
bool negativeTests() {
    State g{0,0.18,12};
    auto off=detect(render(0,0,g,-1,0,false),cam,"blue");
    auto done=detect(render(0,0,g,-1,31,true),cam,"red");
    auto many=detect(render(0,0,g,-2,0,false),cam,"blue");
    auto wrong=detect(render(0,0,g,1,0,false),cam,"red");
    return off.targets.empty() && !done.pose && done.targets.size()==5 && !many.pose && many.targets.size()==5 && wrong.targets.empty();
}

bool turnTests() {
    double worstYaw=0,worstPitch=0;
    int count=0;
    for(bool red:{false,true}) for(double yaw:{-.08,0.,.08}) for(double pitch:{.14,.23}) {
        const State state{yaw,pitch,12};
        Tracker tracker;
        for(int i=0;i<5;++i) {
            const auto image=render(0,0,state,i,0,red);
            const auto c=tracker.update(detect(image,cam,red?"red":"blue"),cam,state,i/30.);
            if(!c.valid) return false;
            // Compare against the known plate center, independently of the camera ray.
            const auto p=location(angle(0,i,0));
            const double dy=atan2(-p[0],1.954)-yaw;
            const double dp=atan2(p[2],hypot(p[0],1.954))-pitch;
            worstYaw=std::max(worstYaw,std::abs(c.turnYaw-dy)*180/CV_PI);
            worstPitch=std::max(worstPitch,std::abs(c.turnPitch-dp)*180/CV_PI);
            ++count;
        }
        const auto lost=tracker.update({},cam,state,.2);
        if(lost.valid || lost.ready) return false;
    }
    std::cout<<"turn cases="<<count<<" max_yaw_deg="<<worstYaw<<" max_pitch_deg="<<worstPitch<<'\n';
    return count==60 && worstYaw<.1 && worstPitch<.1;
}

bool screenLightTests() {
    const auto k=Camera::sim(440,240);
    for(bool red:{false,true}) for(bool dim:{false,true}) {
        cv::Mat image(240,440,CV_8UC3,cv::Scalar::all(30));
        const int peak=dim?110:255;
        const cv::Scalar rim=red?cv::Scalar(16,peak/2,peak):cv::Scalar(peak,peak/2,16);
        const cv::Scalar core=red?cv::Scalar(8,peak,peak):cv::Scalar(peak,peak,8);
        auto light=[&](int x,int y,int w,int h,bool colored) {
            cv::Rect box(x-w/2,y-h/2,w,h);
            image(box).setTo(colored?rim:core);
            image(cv::Rect(box.x+2,box.y+2,w-4,h-4)).setTo(core);
        };
        // Broad radial lights alone must not form an active pair. With an
        // aligned tangential pair they complete a motion-blurred cross.
        for(int s:{-24,24}) {
            light(100,120+s,22,22,true);
            light(260+s,120,30,13,true);
            light(370+s,120,22,11,false);
            image(cv::Rect(250+s,185,20,10)).setTo(red?cv::Scalar(79,22,8):cv::Scalar(8,22,79));
        }
        image.at<cv::Vec3b>(20,20)=red?cv::Vec3b(0,0,255):cv::Vec3b(255,0,0);
        auto pair=detect(image,k,"both");
        if(pair.pose || pair.targets.size()!=1 || pair.targets[0].pending() ||
           cv::norm(pair.targets[0].center-P(260,120))>1) return false;
        for(int s:{-24,24}) light(100+s,120,30,13,true);
        auto cross=detect(image,k,"both");
        if(!cross.pose || cross.targets.size()!=2 || cv::norm(cross.pixel-P(100,120))>1 ||
           !detect(image,k,red?"blue":"red").targets.empty()) return false;
    }
    return true;
}

bool screenBackgroundTests() {
    const auto k=Camera::sim(640,360);
    for(bool red:{false,true}) {
        const cv::Scalar lamp=red?cv::Scalar(20,40,245):cv::Scalar(245,105,20);
        const cv::Scalar other=red?cv::Scalar(245,105,20):cv::Scalar(20,40,245);
        cv::Mat image(360,640,CV_8UC3,cv::Scalar::all(45));
        // A closed screen border surrounds the lights. Bright neutral holes in
        // a colored panel must not become lamps when we traverse nested contours.
        cv::rectangle(image,{28,18,584,230},lamp,5);
        cv::rectangle(image,{55,35,180,45},lamp,cv::FILLED);
        for(int dx:{-24,24}) cv::rectangle(image,{134+dx,52,22,11},cv::Scalar::all(210),cv::FILLED);
        if(!detect(image,k,"both").targets.empty()) return false;

        for(int d:{-24,24}) {
            cv::rectangle(image,{144+d,143,23,11},lamp,cv::FILLED);
            cv::rectangle(image,{150,137+d,11,23},lamp,cv::FILLED);
            cv::rectangle(image,{375+d,122,21,11},lamp,cv::FILLED);
        }
        cv::line(image,{155,124},{179,148},lamp,1); // smear between two neighbors
        for(int d:{-8,8}) {
            cv::rectangle(image,{300+d,301,8,5},lamp,cv::FILLED);
            cv::rectangle(image,{470+d,301,8,5},other,cv::FILLED);
        }
        auto result=detect(image,k,"both");
        if(!result.pose || cv::norm(result.pixel-P(155,148))>1 || result.targets.size()!=2) return false;
        for(const auto& t:result.targets) if(!t.pending() && cv::norm(t.center-P(385,127))>1) return false;
    }
    return true;
}
}

int bench(bool video) {
    cv::VideoWriter out;
    std::ofstream log;
    if(video) {
        if(!out.open("bench.avi",cv::VideoWriter::fourcc('M','J','P','G'),30,{W,H})) return 1;
        log.open("bench.csv");
        log<<"mode,frame,side,pose,active,center_px,depth_mm,reprojection_px,yaw_rad,pitch_rad,omega,valid\n";
    }
    bool pass=negativeTests();
    std::cout<<"off/active/ambiguous/wrong-side: "<<(pass?"OK":"FAIL")<<'\n';
    const bool screen=screenLightTests();
    std::cout<<"clipping/dim/blur/color distractors: "<<(screen?"OK":"FAIL")<<'\n';
    const bool background=screenBackgroundTests();
    std::cout<<"screen border/holes/reflections: "<<(background?"OK":"FAIL")<<'\n';
    const bool turn=turnTests();
    std::cout<<"geometric turn / lost target: "<<(turn?"OK":"FAIL")<<'\n';
    pass=pass && screen && background && turn;
    for(int m=0;m<4;++m) {
        State g{0,0.18,12}; Tracker tr;
        double pixel=0,depth=0,rms=0;
        int good=0,correct=0,valid=0;
        const int order[]={2,0,3,1,4};
        for(int f=0;f<180;++f) {
            double t=f/30.;int active=0,step=f/36;
            for(int a=0;a<step;++a) active|=1<<order[a];
            int id=order[step];bool red=m%2;
            auto frame=render(m,t,g,id,active,red);
            auto r=detect(frame,cam,red?"red":"blue");
            auto cmd=tr.update(r,cam,g,t);
            auto truth=location(angle(m,id,t));
            int num=0;for(auto& d:r.targets) num+=!d.pending();
            double e=-1,z=-1,err=-1;
            if(r.pose) {
                e=cv::norm(r.pixel-uv(truth,g));z=1000*std::abs(r.pose->t[2]-optical(truth,g)[2]);err=r.pose->rms;
                pixel+=e;depth+=z;rms+=err;++good;
                if(num==step && e<2) ++correct;
            }
            valid+=cmd.valid;
            if(!video) continue;
            log<<names[m]<<','<<f<<','<<(red?"red":"blue")<<','<<bool(r.pose)<<','<<num<<','<<e<<','<<z<<','<<err<<','<<cmd.yaw<<','<<cmd.pitch<<','<<cmd.omega<<','<<cmd.valid<<'\n';
            if(f==110) cv::imwrite("raw"+std::to_string(m)+".png",frame);
            annotate(frame,r);
            auto label=[&](int x,int y,std::string s,double size,cv::Scalar c){cv::putText(frame,s,{x,y},0,size,c,1,cv::LINE_AA);};
            cv::Scalar white(245,244,239),aqua(204,233,92);
            label(26,44,"DAWN  /  VISION     +     LOCAL SYNTHETIC TEST     /     NOT GAZEBO",0.68,aqua);
            label(28,132,names[m],0.97,white);
            label(28,170,red?"RED   /   30 FPS clip":"BLUE   /   30 FPS clip",0.56,white);
            label(28,245,"DETECTED",0.55,aqua);
            label(28,281,cv::format("Pending   %d",int(r.targets.size())-num),0.66,white);
            label(28,316,cv::format("Active     %d",num),0.66,white);
            label(28,410,"SIM SETPOINT",0.55,aqua);
            label(28,445,cv::format("Yaw     %+.2f deg",cmd.yaw*180/CV_PI),0.62,white);
            label(28,479,cv::format("Pitch    %+.2f deg",cmd.pitch*180/CV_PI),0.62,white);
            label(28,513,cv::format("Rate    %+.2f rad/s",cmd.omega),0.62,white);
            label(28,656,"Scripted light changes   /   no scored hits",0.52,white);
            if(f==110) cv::imwrite("result"+std::to_string(m)+".png",frame);
            out.write(frame);
        }
        std::cout<<names[m]<<" pose="<<good<<" exact="<<correct<<" valid="<<valid<<" center_px="<<pixel/std::max(1,good)<<" depth_mm="<<depth/std::max(1,good)<<" rms="<<rms/std::max(1,good)<<'\n';
        pass=loopTest(m) && pass && correct>=175 && valid>=175 && depth<good*60;
    }
    return pass?0:2;
}
}
