#include "vision.hpp"
#include "rotor.hpp"
#include <iostream>
#include <filesystem>
#include <ctime>
#ifdef DAWN_USB
int runUsb(const std::string& replay);
#endif

int main(int argc,char** argv) try {
    using namespace dawn;
    std::string mode=argc>1?argv[1]:"demo";
    if(mode=="rotor") return rotor(argc-1,argv+1);
#ifdef DAWN_USB
    if(mode=="usb" && argc==2) return runUsb({});
    if(mode=="usb-replay" && argc==3) return runUsb(argv[2]);
#endif
    if(mode=="test" || mode=="demo") return bench(mode=="demo");
    if((mode!="camera" && mode!="video" && mode!="image") || argc<3) {
        std::cerr<<"dawn demo | test | camera INDEX | video FILE | image FILE  [both|red|blue] [--record] [--headless] [--calib=FILE]\n";
        return 1;
    }
    std::string side="both",calib;
    bool record=false,show=true;
    for(int i=3;i<argc;++i) {
        std::string a=argv[i];
        if(a=="--record") record=true;
        else if(a=="--headless") show=false;
        else if(a.rfind("--calib=",0)==0) calib=a.substr(8);
        else if(a=="red" || a=="blue" || a=="both") side=a;
        else throw std::runtime_error("Unexpected option: "+a);
    }
    cv::VideoCapture cap;
    cv::Mat frame,K,D;
    int w=0,h=0;
    if(!calib.empty()) {
        cv::FileStorage f(calib,cv::FileStorage::READ);
        f["K"]>>K; f["D"]>>D; f["width"]>>w; f["height"]>>h;
        K.convertTo(K,CV_64F);
        if(K.rows!=3||K.cols!=3||K.at<double>(0,0)<=0||K.at<double>(1,1)<=0) throw std::runtime_error("Invalid K");
    }
    if(mode=="image") frame=cv::imread(argv[2]);
    else {
        if(mode=="camera") {
            cap.open(std::stoi(argv[2]));
            cap.set(cv::CAP_PROP_FRAME_WIDTH,w?w:1280);cap.set(cv::CAP_PROP_FRAME_HEIGHT,h?h:720);
        } else cap.open(argv[2]);
        if(!cap.isOpened()) throw std::runtime_error("Cannot open input. Check camera permission, index or filename.");
        cap.read(frame);
    }
    if(frame.empty()) throw std::runtime_error("No image received");
    auto k=Camera::sim(frame.cols,frame.rows);
    if(!K.empty()) {
        if(frame.cols!=w || frame.rows!=h) throw std::runtime_error("Calibration resolution mismatch");
        k={K.at<double>(0,0),K.at<double>(1,1),K.at<double>(0,2),K.at<double>(1,2)};
    }
    cv::VideoWriter writer;
    double fps=mode=="image"?0:cap.get(cv::CAP_PROP_FPS);
    if(!(fps>=1 && fps<=240)) fps=30;
    std::string base=mode+"_"+std::to_string(std::time(nullptr));
    if(record && mode!="image" && !writer.open(base+".avi",cv::VideoWriter::fourcc('M','J','P','G'),fps,frame.size()))
        throw std::runtime_error("Cannot create video");
    int frames=0,valid=0;
    do {
        if(!D.empty()) {cv::Mat out;cv::undistort(frame,out,K,D);frame=out;}
        auto result=detect(frame,k,side);
        ++frames; valid+=result.pose.has_value();
        annotate(frame,result);
        std::string label=mode+cv::format("  #%d  ",frames)+(K.empty()?"60 deg FOV assumption":"calibrated K");
        cv::putText(frame,label,{10,24},0,0.55,{0,0,0},3,cv::LINE_AA);
        cv::putText(frame,label,{10,24},0,0.55,{255,255,255},1,cv::LINE_AA);
        if(writer.isOpened()) writer.write(frame);
        if(mode=="image") cv::imwrite(base+".png",frame);
        if(show) {
            cv::imshow("Dawn Vision",frame);
            int key=cv::waitKey(mode=="image"?0:mode=="video"?cvRound(1000/fps):1);
            if(key==27 || key=='q' || cv::getWindowProperty("Dawn Vision",cv::WND_PROP_VISIBLE)<1) break;
        }
    } while(mode!="image" && cap.read(frame));
    std::cout<<"frames="<<frames<<" pose="<<valid<<'\n';
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
