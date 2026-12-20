#include "field.hpp"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <opencv2/core/utils/logger.hpp>

namespace field {
using P=cv::Point;
using V=cv::Vec3d;
using Color=cv::Scalar;
const auto cam=dawn::Camera::sim(1280,720);
constexpr double plane=1.942, hub=.433;

std::istream& operator>>(std::istream& in,Snapshot& s) {
    in>>s.frame>>s.seed>>s.red>>s.practice>>s.mode>>s.fire>>s.done>>s.score>>s.shots
      >>s.state.yaw>>s.state.pitch>>s.state.speed>>s.remaining>>s.flight
      >>s.event>>s.ix>>s.iz>>s.offset;
    for(auto& n:s.hits) in>>n;
    for(auto& a:s.angle) in>>a;
    for(auto& n:s.lights) in>>n;
    return in;
}

// This renderer is the boundary between simulated world state and pixel-only perception.
struct CameraView {
    double cy,sy,cp,sp;
    explicit CameraView(dawn::State g):cy(cos(g.yaw)),sy(sin(g.yaw)),cp(cos(g.pitch)),sp(sin(g.pitch)) {}
    P project(V p) const {
        double right=cy*p[0]+sy*p[1], ahead=-sy*p[0]+cy*p[1];
        double down=ahead*sp-p[2]*cp+.075, depth=ahead*cp+p[2]*sp-.036;
        depth=std::max(depth,.12);
        return {cvRound(cam.cx+cam.fx*right/depth), cvRound(cam.cy+cam.fy*down/depth)};
    }
    void disk(cv::Mat& img,V center,double radius,Color color) const {
        std::array<P,64> pts;
        for(size_t i=0;i<pts.size();++i) {
            double phi=2*CV_PI*i/pts.size();
            pts[i]=project(center+V(radius*cos(phi),0,radius*sin(phi)));
        }
        cv::fillConvexPoly(img,pts.data(),int(pts.size()),color,cv::LINE_AA);
    }
    void rect(cv::Mat& img,V c,V d,V n,Color color) const {
        P pts[]{project(c-d-n),project(c+d-n),project(c+d+n),project(c-d+n)};
        cv::fillConvexPoly(img,pts,4,color,cv::LINE_AA);
    }
    cv::Mat render(const Snapshot& s) const {
        cv::Mat img(720,1280,CV_8UC3,Color(62,54,49));
        auto line=[&](V a,V b,Color c,int size=1){cv::line(img,project(a),project(b),c,size,cv::LINE_AA);};
        for(int i=-8;i<=8;++i) line({.40*i,4.3,-.495},{.40*i,4.3,2.5},{78,68,60});
        for(int i=0;i<=7;++i) line({-3.2,4.3,.4*i-.495},{3.2,4.3,.4*i-.495},{78,68,60});
        V x(1,0,0),y(0,1,0),z(0,0,1);
        rect(img,{0,4.30,-.395},2.5*x,.10*z,{109,111,109});
        rect(img,{0,2.45,-.495},2.5*x,1.8*y,{97,101,103});
        rect(img,{0,2.07,-.395},1.4*x,1.1465*y,{128,132,134});
        rect(img,{0,2.07,-.295},.90*x,.58*y,{101,115,115});
        rect(img,{0,2.07,-.195},.25*x,.4*y,{157,170,167});
        rect(img,{0,1.67,-.245},.25*x,.05*z,{88,104,99});
        for(double sign:{-1.,1.}) {
            V base(sign*.175,2.01,-.195);
            line(base,{sign*.065,2.01,hub+.025},{154,155,151},21);
            line(base,{sign*.065,2.01,hub+.025},{209,211,207},6);
        }
        V origin(0,plane,hub);
        for(double a:s.angle) {
            V u(cos(a),0,sin(a)),v(-sin(a),0,cos(a));
            for(double sign:{-1.,1.}) {
                V b=origin+sign*.022*v;
                line(b,b+.35*u,{31,30,32},14);
                line(b,b+.35*u,{167,172,172},8);
                line(b,b+.35*u,{98,101,102},3);
            }
        }
        disk(img,origin,.068,{27,28,33});disk(img,origin,.059,{166,171,175});
        disk(img,origin,.045,{61,66,69});disk(img,origin,.028,{39,42,43});
        for(int i=0;i<8;++i) disk(img,origin+.052*V(cos(i*CV_PI/4),0,sin(i*CV_PI/4)),.0035,{75,75,75});
        for(int i=0;i<5;++i) {
            double a=s.angle[i];
            V c=origin+.35*V(cos(a),0,sin(a));
            disk(img,c+.003*x-.005*z,.098,{22,23,25});
            disk(img,c,.0975,{186,193,196});disk(img,c,.092,{63,65,67});
            disk(img,c,.080,{49,51,53});disk(img,c,.019,{80,82,84});
            for(int j=0;j<4;++j) {
                double b=a+j*CV_PI/2;
                V u(cos(b),0,sin(b)),v(-sin(b),0,cos(b));
                V center=c+.0475*u;
                bool lit=s.lights[i]==1 || (s.lights[i]==2 && j%2);
                rect(img,center,.023*u,.0125*v,{17,18,20});
                Color led=s.red?Color(33,40,255):Color(255,112,8);
                rect(img,center,.0205*u,.010*v,lit?led:Color(37,38,38));
                disk(img,c+.06*(u+v),.003,{137,143,144});
            }
        }
        cv::GaussianBlur(img,img,{3,3},.75);
        return img;
    }
};

constexpr const char* window="DAWN   /   ROBOMINI 2027   -   LOCAL FIELD";
int button=0;
void mouse(int event,int x,int y,int,void*) {
    if(event==cv::EVENT_LBUTTONUP) button=controlAt(x,y);
}
int interact(const Snapshot& s,const cv::Mat& frame,const dawn::Result& r,const dawn::Command& c,const cv::Mat& screen) {
    bool paused=false;
    cv::imshow(window,screen);
    for(;;) {
        int key=cv::waitKey(32);
        if(key==27 || key=='q' || cv::getWindowProperty(window,cv::WND_PROP_VISIBLE)<1) return 8;
        if(key>='0' && key<='4') button=key-'0'+1;
        if(key=='r') button=9;
        if(key=='c') button=6;
        if(key=='f') button=7;
        if(key==' ') button=10;
        int action=button;button=0;
        if(action==10) {
            if(s.done) return 9;
            paused=!paused;
            if(paused) cv::imshow(window,dashboard(s,frame,r,c,true));
        } else if(action) return action;
        if(!paused && !s.done) return 0;
    }
}

int run(int argc,char** argv) {
    bool display=true,record=false;
    for(int i=1;i<argc;++i) {
        std::string a=argv[i];
        if(a=="--headless") display=false;
        else if(a=="--video") record=true;
        else return 1;
    }
    cv::utils::logging::setLogLevel(cv::utils::logging::LOG_LEVEL_ERROR);
    if(display) {
        cv::namedWindow(window,cv::WINDOW_NORMAL|cv::WINDOW_KEEPRATIO);
        cv::resizeWindow(window,1150,690);
        cv::setMouseCallback(window,mouse);
    }
    cv::VideoWriter writer;
    if(record && !writer.open("local.avi",cv::CAP_OPENCV_MJPEG,cv::VideoWriter::fourcc('M','J','P','G'),fps,{width,height}))
        throw std::runtime_error("Cannot start local.avi");
    Snapshot s;
    dawn::Tracker tracker;
    int lastMode=-1;
    std::cout<<std::setprecision(10);
    while(std::cin>>s) {
        if(!s.frame || s.mode!=lastMode) tracker={};
        lastMode=s.mode;
        CameraView view(s.state);
        cv::Mat frame=view.render(s);
        auto r=dawn::detect(frame,cam,s.red?"red":"blue");
        auto c=tracker.update(r,cam,s.state,double(s.frame)/fps);
        int action=0;
        if(record || display) {
            if(s.event==1 || s.event==2) {
                P p=view.project({s.ix,plane,s.iz});
                cv::circle(frame,p,9,{19,120,250},-1,cv::LINE_AA);
                cv::circle(frame,p,9,{245,250,255},2,cv::LINE_AA);
            }
            auto screen=dashboard(s,frame,r,c,false);
            if(record) {
                writer.write(screen);
                if(s.frame==50 || s.done) cv::imwrite(s.done?"finish.png":"camera.png",screen);
                if(s.done) for(int i=0;i<42;++i) writer.write(screen);
            }
            if(display) action=interact(s,frame,r,c,screen);
        }
        std::cout<<action<<' '<<c.valid<<' '<<c.ready<<' '<<c.yaw<<' '<<c.pitch<<' '<<c.omega
                 <<' '<<(r.pose?r.pose->t[2]:-1)<<' '<<(r.pose?r.pose->rms:-1)
                 <<' '<<c.turnYaw<<' '<<c.turnPitch;
        const auto pose=r.pose.value_or(dawn::Pose{});
        std::cout<<' '<<pose.t[0]<<' '<<pose.t[1];
        for(double v:pose.r.val) std::cout<<' '<<v;
        std::cout<<std::endl;
        if(action==8) break;
    }
    return 0;
}
}
int main(int argc,char** argv) try {
    return field::run(argc,argv);
} catch(const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
