#include "vision.hpp"
#include "rotor.hpp"
#include <windows.h>
#include <dshow.h>
#include <wrl/client.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {
using Microsoft::WRL::ComPtr;
using Clock=std::chrono::steady_clock;
namespace fs=std::filesystem;
constexpr char window[]="Dawn | Camera preview";

std::string utf8(BSTR name) {
    int n=SysStringLen(name);
    std::string text(WideCharToMultiByte(CP_UTF8,0,name,n,nullptr,0,nullptr,nullptr),0);
    WideCharToMultiByte(CP_UTF8,0,name,n,text.data(),int(text.size()),nullptr,nullptr);
    return text;
}
// Use the same enumeration order as CAP_DSHOW. Reading a device name never opens a stream.
int selectDevice() {
    struct ComScope {
        HRESULT hr=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
        ~ComScope(){if(SUCCEEDED(hr)) CoUninitialize();}
    } com;
    ComPtr<ICreateDevEnum> devices;
    ComPtr<IEnumMoniker> names;
    if(FAILED(CoCreateInstance(CLSID_SystemDeviceEnum,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&devices))) ||
       devices->CreateClassEnumerator(CLSID_VideoInputDeviceCategory,&names,0)!=S_OK)
        throw std::runtime_error("未找到摄像头。请接好 USB 摄像头后重试。");
    std::cout<<"破晓队 | 摄像头拍屏测试\n\n";
    int count=0;
    ComPtr<IMoniker> item;
    while(names->Next(1,item.ReleaseAndGetAddressOf(),nullptr)==S_OK) {
        ComPtr<IPropertyBag> props;
        std::string name="Camera";
        if(SUCCEEDED(item->BindToStorage(nullptr,nullptr,IID_PPV_ARGS(&props)))) {
            VARIANT v;VariantInit(&v);
            if(SUCCEEDED(props->Read(L"FriendlyName",&v,nullptr)) && v.vt==VT_BSTR) name=utf8(v.bstrVal);
            VariantClear(&v);
        }
        std::cout<<"  ["<<count++<<"]  "<<name<<'\n';
    }
    if(!count) throw std::runtime_error("未发现视频输入设备。");
    std::cout<<"\n输入外接摄像头编号，按回车预览。直接回车退出。\n"
             <<"预览后点一下画面：S 拍电脑本屏（自动录 36 秒），R 拍手机，Q 结束。\n";
    for(std::string line;std::cout<<"> "<<std::flush && std::getline(std::cin,line);) {
        if(line.empty() || line=="q" || line=="Q") break;
        int index;char extra;
        std::istringstream input(line);
        if(input>>index && !(input>>extra) && index>=0 && index<count) return index;
        std::cout<<"请输入列表中的数字。\n";
    }
    return -1;
}

struct Recording {
    std::string path;
    cv::VideoWriter original,marked;
    std::ofstream stats;
    int frames=0,locked=0;
    void start(bool replay,cv::Size size,double fps) {
        fs::create_directories("recordings");
        const auto stamp=std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        path=std::string("recordings/")+(replay?"replay_":"camera_")+std::to_string(stamp)+"/";
        if(!fs::create_directory(path)) throw std::runtime_error("无法新建录像目录。");
        const int codec=cv::VideoWriter::fourcc('M','J','P','G');
        stats.open(path+"frames.csv");
        if(!stats || !original.open(path+"raw.avi",cv::CAP_OPENCV_MJPEG,codec,fps,size) ||
           !marked.open(path+"marked.avi",cv::CAP_OPENCV_MJPEG,codec,fps,size))
            throw std::runtime_error("无法创建录像，请检查写入权限和剩余空间。");
        stats<<"frame,elapsed_s,pending,active,pose,center_x,center_y,reprojection_px\n";
    }
    void append(const cv::Mat& raw,const cv::Mat& image,const dawn::Result& r,double elapsed) {
        original.write(raw);marked.write(image);
        int pending=0;
        for(const auto& t:r.targets) pending+=t.pending();
        stats<<frames++<<','<<elapsed<<','<<pending<<','<<r.targets.size()-pending<<','<<bool(r.pose)<<',';
        if(r.pose) {
            ++locked;
            stats<<r.pixel.x<<','<<r.pixel.y<<','<<r.pose->rms;
        } else stats<<",,";
        stats<<'\n';
    }
};
}

int runUsb(const std::string& replay) {
    const bool live=replay.empty();
    cv::VideoCapture cap;
    if(live) {
        int index=selectDevice();
        if(index<0) return 0;
        if(!cap.open(index,cv::CAP_DSHOW)) throw std::runtime_error("摄像头打开失败。请关闭占用它的程序，检查权限并重试。");
        cap.set(cv::CAP_PROP_FRAME_WIDTH,1280);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT,720);
        // Prefer compressed USB transport. Some cameras stall on raw 720p YUY2.
        cap.set(cv::CAP_PROP_FOURCC,cv::VideoWriter::fourcc('M','J','P','G'));
    } else if(!cap.open(replay)) throw std::runtime_error("Cannot open replay");
    double fps=cap.get(cv::CAP_PROP_FPS);
    if(!(fps>=1 && fps<=120)) fps=30;
    cv::Mat raw;
    if(!cap.read(raw) || raw.empty()) throw std::runtime_error("没有收到画面，请检查摄像头连接。");
    auto k=dawn::Camera::sim(raw.cols,raw.rows);
    if(live) {
        cv::namedWindow(window,cv::WINDOW_NORMAL|cv::WINDOW_KEEPRATIO);
        cv::resizeWindow(window,960,cvRound(960.*raw.rows/raw.cols));
    }
    enum class Mode { Preview, Screen, Phone, Replay };
    Mode mode=live?Mode::Preview:Mode::Replay;
    Recording clip;
    auto start=Clock::now();
    int warmFrames=0,previewFrames=0;
    for(;;) {
        bool screen=mode==Mode::Screen;
        const double t=live?std::chrono::duration<double>(Clock::now()-start).count():clip.frames/fps;
        // Allow exposure and focus to settle after switching to the full-screen target.
        double elapsed=screen?t-4.:t;
        if(screen && elapsed>=dawn::rotorSeconds) break;
        if(screen && t>=1 && t<4) ++warmFrames;
        bool save=mode!=Mode::Preview && elapsed>=0;
        if(save && clip.path.empty()) {
            if(screen && warmFrames>=6) fps=warmFrames/3.;
            clip.start(!live,raw.size(),fps);
        }
        auto r=dawn::detect(raw,k,"both");
        auto image=raw.clone();
        dawn::annotate(image,r);
        std::string tag=!live?"REPLAY":save?"CAMERA  /  SCREEN TEST  /  REC":"CAMERA  /  PREVIEW";
        tag+=cv::format("  #%d   |   assumed FOV 60 deg",save?clip.frames:previewFrames++);
        if(save) tag+=cv::format("   %.2f s",elapsed);
        double size=std::min(.62,raw.cols/1400.);
        cv::putText(image,tag,{12,24},0,size,{0,0,0},3,cv::LINE_AA);
        cv::putText(image,tag,{12,24},0,size,{255,255,255},1,cv::LINE_AA);
        if(save) clip.append(raw,image,r,elapsed);
        if(live) {
            if(screen) cv::imshow(window,dawn::screenTarget(std::max(0.,elapsed),cv::getWindowImageRect(window).size()));
            else cv::imshow(window,image);
            int key=cv::waitKey(1);
            if(key==27 || key=='q' || key=='Q' || cv::getWindowProperty(window,cv::WND_PROP_VISIBLE)<1) break;
            if(mode==Mode::Preview && (key=='s'||key=='S'||key=='r'||key=='R')) {
                mode=(key=='s'||key=='S')?Mode::Screen:Mode::Phone;
                if(mode==Mode::Screen) cv::setWindowProperty(window,cv::WND_PROP_FULLSCREEN,cv::WINDOW_FULLSCREEN);
                start=Clock::now();
            }
        }
        if(!cap.read(raw) || raw.empty()) {
            if(live) throw std::runtime_error("摄像头画面中断，请检查 USB 连接。");
            break;
        }
    }
    if(clip.frames) std::cout<<clip.path<<" frames="<<clip.frames<<" pose="<<clip.locked<<'\n';
    return 0;
}
