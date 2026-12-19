#include "vision.hpp"
#include "rotor.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

namespace {
using P=cv::Point2d;
using C=cv::Scalar;
constexpr int fps=30, seconds=dawn::rotorSeconds, W=1920, H=1080;
constexpr double scale=1.08; // pixels/mm in the stimulus, not the physical display scale
const P hub(W/2.,H/2.);
const C steel(179,179,176), dark(42,41,40), black(25,25,25);
P unit(double a) { return {std::cos(a),std::sin(a)}; }
void disk(cv::Mat& m,P c,double radius,C col,int thickness=-1) {
    cv::circle(m,c,cvRound(radius),col,thickness,cv::LINE_AA);
}
void stroke(cv::Mat& m,P a,P b,C color,int width=1) {
    cv::line(m,a,b,color,width,cv::LINE_AA);
}
void bar(cv::Mat& m,P c,P u,double a,double b,C color) {
    P v(-u.y,u.x);
    cv::Point pts[]={c-u*a-v*b,c+u*a-v*b,c+u*a+v*b,c-u*a+v*b};
    cv::fillConvexPoly(m,pts,4,color,cv::LINE_AA);
}
cv::Mat backplate() {
    cv::Mat m(H,W,CV_8UC3,C(83,81,79));
    disk(m,hub,515,{59,58,57});disk(m,hub,514,{154,153,149},2);
    disk(m,hub,492,{72,71,70});disk(m,hub,491,{110,109,106},1);
    for(int i=0;i<180;++i) {
        P d=unit(i*CV_PI/90);
        stroke(m,hub+d*(i%5==0?495:501),hub+d*508,{159,158,155},i%5==0?2:1);
    }
    for(int r:{271,285,378,471}) disk(m,hub,r,{97,96,94},1);
    return m;
}

struct Pattern {
    bool red;
    int pending,active;
    double phase;
};
Pattern pattern(int frame) {
    double t=(frame%(fps*seconds))/double(fps);
    bool red=t>=18;
    if(red) t-=18;
    // Six seconds for focus, then exactly one 12-second turn. Both states stay visible.
    int step=int(t/3);
    constexpr int order[]={0,3,1,4,2};
    int active=0;
    for(int j=1;j<=1+step%4;++j) active|=1<<order[(step+5-j)%5];
    return {red,order[step%5],active,(red?-1:1)*std::max(t-6.,0.)*CV_PI/6};
}
P center(const Pattern& p,int i) {return hub+unit(p.phase-CV_PI/2+i*2*CV_PI/5)*(350*scale);}
cv::Mat draw(int frame) {
    static const cv::Mat bg=backplate();
    cv::Mat m=bg.clone();
    auto p=pattern(frame);
    for(int i=0;i<5;++i) {
        P c=center(p,i),u=(c-hub)/(350*scale),v(-u.y,u.x);
        for(int side:{-1,1}) {
            P d=v*(side*23.);
            stroke(m,hub+d,c+d,black,24);stroke(m,hub+d,c+d,steel,17);
            stroke(m,hub+d,c+d,{96,96,94},8);stroke(m,hub+d,c+d,{135,135,133},3);
        }
        for(double length:{133.,217.}) {
            P pt=hub+length*u;
            bar(m,pt,u,12,34,dark);bar(m,pt,u,8,32,{134,133,131});
            for(int s:{-1,1}) disk(m,pt+v*(s*23.),4,dark);
        }
        double r=97.5*scale;
        disk(m,c,r+3,black);disk(m,c,r,steel);disk(m,c,r-6,{71,71,69});
        disk(m,c,r-13,{34,34,33});disk(m,c,r-14,{115,113,110},1);
        disk(m,c,20,{56,56,55});disk(m,c,12,black);disk(m,c,6,{76,75,74});
        for(int j=0;j<4;++j) {
            P dir=unit(p.phase-CV_PI/2+i*2*CV_PI/5+j*CV_PI/2);
            P screw=c+60.*(dir+P(-dir.y,dir.x));
            disk(m,screw,5,black);disk(m,screw,3,steel);
            P mid=c+dir*(47.5*scale);
            bool on=i==p.pending || ((p.active&(1<<i)) && (j%2));
            C lamp=p.red?C(27,31,249):C(255,108,4);
            bar(m,mid,dir,25.5,14,black);
            bar(m,mid,dir,20.5*scale,10.*scale,on?lamp:C(57,57,55));
        }
    }
    disk(m,hub,79,black);disk(m,hub,74,steel);disk(m,hub,65,{94,93,90});
    disk(m,hub,48,dark);disk(m,hub,38,steel);disk(m,hub,29,black);
    disk(m,hub,17,{83,82,79});disk(m,hub,10,dark);
    for(int i=0;i<10;++i) {
        P p0=hub+unit(p.phase+i*CV_PI/5)*56.;
        disk(m,p0,5,black);disk(m,p0,3,steel);
    }
    return m;
}
bool check(cv::Mat input,int n,bool smaller) {
    if(smaller) {
        cv::resize(input,input,{800,450},0,0,cv::INTER_AREA);
        cv::GaussianBlur(input,input,{5,5},1.2);
    }
    auto expected=pattern(n);
    auto r=dawn::detect(input,dawn::Camera::sim(input.cols,input.rows),"both");
    int count=0;
    for(int i=0;i<5;++i) if(expected.active&(1<<i)) ++count;
    const double error=cv::norm(P(r.pixel)-center(expected,expected.pending)*(double(input.cols)/W));
    bool ok=r.pose && int(r.targets.size())==count+1 && error<2.5;
    if(!ok) {
        static int logged=0;
        if(++logged<=12) std::cerr<<"frame="<<n<<" width="<<input.cols<<" targets="<<r.targets.size()
            <<" expected="<<count+1<<" crosses="<<std::count_if(r.targets.begin(),r.targets.end(),
                [](auto& t){return t.pending();})<<" pose="<<bool(r.pose)<<" error="<<error<<'\n';
    }
    return ok;
}
}

cv::Mat dawn::screenTarget(double elapsed,cv::Size size) {
    cv::Mat source=draw(int(elapsed*fps));
    if(size.width<=0 || size.height<=0 || size==source.size()) return source;
    double fit=std::min(double(size.width)/W,double(size.height)/H);
    int w=cvRound(W*fit),h=cvRound(H*fit);
    cv::Mat display(size,CV_8UC3,C(83,81,79));
    cv::Mat rect=display(cv::Rect((size.width-w)/2,(size.height-h)/2,w,h));
    cv::resize(source,rect,rect.size(),0,0,cv::INTER_LINEAR);
    return display;
}

int dawn::rotor(int argc,char** argv) {
    const std::string mode=argc>1?argv[1]:"play";
    if(mode=="test" || mode=="check") {
        cv::VideoCapture cap;
        const bool file=mode=="check";
        if(file && (argc!=3 || !cap.open(argv[2]))) return 1;
        int good=0,small=0,total=0;
        for(int n=0;n<fps*seconds;n+=file?1:15) {
            cv::Mat m;
            if(file) {if(!cap.read(m)) return 2;} else m=draw(n);
            good+=check(m,n,false);small+=check(m,n,true);++total;
        }
        std::cout<<"frames="<<total<<" exact="<<good<<" reduced_blurred="<<small<<'\n';
        return good==total && small==total?0:2;
    }
    if(mode=="export" && argc==3) {
        cv::VideoWriter out(argv[2],cv::CAP_OPENCV_MJPEG,cv::VideoWriter::fourcc('M','J','P','G'),fps,{W,H});
        if(!out.isOpened()) throw std::runtime_error("Cannot open AVI output");
        for(int n=0;n<fps*seconds;++n) out.write(draw(n));
        return 0;
    }
    if(mode!="play") return 1;
    const char* name="Dawn | Screen target";
    cv::namedWindow(name,cv::WINDOW_NORMAL|cv::WINDOW_KEEPRATIO);
    cv::setWindowProperty(name,cv::WND_PROP_FULLSCREEN,cv::WINDOW_FULLSCREEN);
    using Clock=std::chrono::steady_clock;
    auto last=Clock::now();
    double elapsed=0;
    bool paused=false;
    int shown=-1;
    for(;;) {
        auto now=Clock::now();
        if(!paused) elapsed+=std::chrono::duration<double>(now-last).count();
        last=now;
        int n=int(elapsed*fps)%(seconds*fps);
        if(n!=shown) { cv::imshow(name,screenTarget(elapsed,cv::getWindowImageRect(name).size()));shown=n; }
        int key=cv::waitKey(8);
        if(key==27 || key=='q' || cv::getWindowProperty(name,cv::WND_PROP_VISIBLE)<1) break;
        if(key==' ') paused=!paused;
        if(key=='1' || key=='2') elapsed=key=='1'?0.:18.;
    }
    return 0;
}
