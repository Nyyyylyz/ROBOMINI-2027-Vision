#include "field.hpp"
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace field {
namespace {
using P=cv::Point;
using C=cv::Scalar;
using Rect=cv::Rect;
using S=std::wstring;
const C paper(246,245,242), white(255,255,255), ink(39,36,29), slate(100,95,85),
    border(223,222,216), lime(140,232,193), green(94,117,25), muted(187,185,176),
    coral(69,71,223), blue(205,112,42), gold(81,207,253);
const S names[]={L"全程联调",L"固定靶",L"随机固定靶",L"小能量机关",L"大能量机关"};
const Rect buttons[]={{24,88,204,52},{228,88,205,52},{433,88,205,52},{638,88,205,52},{843,88,205,52},
                     {853,15,112,42},{977,15,171,42},{1284,15,132,42},{1160,15,112,42}};
const int actions[]={1,2,3,4,5,6,7,10,9};
void box(cv::Mat& m,Rect r,C c){cv::rectangle(m,r,c,-1);}
void line(cv::Mat& m,P p,P q,C col,int thick=1){cv::line(m,p,q,col,thick,cv::LINE_AA);}
void dot(cv::Mat& m,P p,int r,C c){cv::circle(m,p,r,c,-1,cv::LINE_AA);}
S fmt(double n,int d=2,bool sign=false) {
    wchar_t buf[48];swprintf_s(buf,48,sign?L"%+.*f":L"%.*f",d,n);return buf;
}

// Use the system's Chinese fonts rather than relying on HighGUI's ASCII-only text.
struct Labels {
    HDC dc=CreateCompatibleDC(nullptr);
    HBITMAP dib=nullptr;
    HGDIOBJ initial=nullptr;
    cv::Mat pixels;
    std::map<int,HFONT> fonts;
    Labels() {
        BITMAPINFO info{};
        auto& h=info.bmiHeader;
        h.biSize=sizeof(h);h.biWidth=width;h.biHeight=-height;h.biPlanes=1;h.biBitCount=32;h.biCompression=BI_RGB;
        void* data=nullptr;dib=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&data,nullptr,0);
        if(!dib || !dc) throw std::runtime_error("Cannot initialize text surface");
        initial=SelectObject(dc,dib);pixels=cv::Mat(height,width,CV_8UC4,data);
        SetBkMode(dc,TRANSPARENT);
    }
    ~Labels(){SelectObject(dc,initial);DeleteObject(dib);DeleteDC(dc);for(auto& it:fonts)DeleteObject(it.second);}
    void put(int x,int y,const S& s,int size,C color,bool bold=false,int align=0) {
        int index=2*size+int(bold);
        if(!fonts.count(index)) fonts[index]=CreateFontW(-size,0,0,0,bold?FW_BOLD:FW_NORMAL,0,0,0,
            DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,DEFAULT_PITCH,L"Microsoft YaHei UI");
        SelectObject(dc,fonts[index]);SetTextColor(dc,RGB(int(color[2]),int(color[1]),int(color[0])));
        SIZE ext{};GetTextExtentPoint32W(dc,s.c_str(),int(s.size()),&ext);
        int left=x-align*ext.cx/2;
        if(left<0 || left+ext.cx>width || y<0 || y+ext.cy>height) throw std::runtime_error("Text outside dashboard");
        TextOutW(dc,left,y,s.c_str(),int(s.size()));
    }
};

void fieldMap(cv::Mat& m,const Snapshot& s) {
    auto map=[](double x,double y){return P(cvRound(1244+60*x),cvRound(619-60*y));};
    auto area=[&](double x,double y,double w,double h,C c) {
        cv::rectangle(m,map(x-w/2,y+h/2),map(x+w/2,y-h/2),c,-1);
    };
    area(0,0,5,4.5,{146,143,134}); area(0,0,4.94,4.44,{239,237,231});
    for(int i=-4;i<=4;++i) {
        line(m,map(i*.5,-2.20),map(i*.5,2.20),{228,226,219});
        line(m,map(-2.45,i*.5),map(2.45,i*.5),{228,226,219});
    }
    for(int side:{-1,1}) {
        C color=side<0?blue:coral;
        area(2.07*side,1.92*side,.80,.60,color);
        area(2.18*side,-1.93*side,.58,.58,color);
        area(2.18*side,-2.35*side,.40,.20,ink);
        for(int k:{-1,1}) dot(m,map(2.18*side+k*.10,-2.35*side),2,white);
        area(0,2.07*side,.30,.30,color);
    }
    area(0,0,2.8,2.293,{203,205,199});area(0,0,1.98,1.46,{180,183,177});
    area(0,0,.5,.8,{131,152,136});
    for(int k:{-1,1}) {
        line(m,map(-.36,.116*k),map(.36,.116*k),ink,3);
        for(double x:{-.33,-.16,0.,.16,.33}) dot(m,map(x,.116*k),2,white);
    }
    int sign=s.red?1:-1;
    P launcher=map(0,2.07*sign);
    C side=s.red?coral:blue;
    std::vector<P> cone{launcher};
    for(double a:{s.state.yaw-.5236,s.state.yaw+.5236})
        cone.push_back(map(sign*1.954*tan(a),sign*.116));
    cv::Mat tint=m.clone();cv::fillConvexPoly(tint,cone,side,cv::LINE_AA);
    cv::addWeighted(m,.84,tint,.16,0,m);
    P end=map(sign*1.954*tan(s.state.yaw),sign*.116);
    line(m,launcher,end,side,2);dot(m,end,5,white);dot(m,end,3,side);
    if(s.flight>=0) dot(m,launcher+(end-launcher)*s.flight,5,{8,139,250});
    cv::circle(m,launcher,14,side,2,cv::LINE_AA);
}
}

int controlAt(int x,int y) {
    for(int i=0;i<9;++i) if(buttons[i].contains(P{x,y})) return actions[i];
    return 0;
}

cv::Mat dashboard(const Snapshot& s,const cv::Mat& input,const dawn::Result& r,const dawn::Command& c,bool paused) {
    cv::Mat screen(height,width,CV_8UC3,paper);
    static Labels labels;
    box(screen,{0,0,width,72},ink);
    for(int i=0;i<3;++i) line(screen,{30+10*i,47},{42+10*i,25},lime,5);
    box(screen,{24,88,1024,52},white);
    for(int i=0;i<5;++i) if(i==s.practice) {
        auto b=buttons[i];box(screen,b,{236,244,227});box(screen,{b.x,136,b.width,4},green);
    }
    for(int i=5;i<9;++i) box(screen,buttons[i],i==7?lime:C(65,61,54));
    dot(screen,{875,36},6,s.red?coral:C(251,177,83));
    dot(screen,{997,36},5,s.fire?lime:muted);
    box(screen,{1072,88,344,310},white);
    box(screen,{1072,414,344,426},white);
    box(screen,{24,716,1024,124},ink);
    for(int x:{280,542,794}) line(screen,{x,737},{x,819},{72,70,65});
    for(int j=0;j<4;++j) {
        int y=205+j*43;
        if(s.mode==j) box(screen,{1084,y-7,320,38},{238,246,231});
        for(int i=0;i<5;++i) dot(screen,{1247+i*21,y+12},6,i<s.hits[j]?green:border);
    }
    fieldMap(screen,s);
    cv::Mat picture=screen(Rect(24,140,1024,576));
    cv::resize(input,picture,picture.size(),0,0,cv::INTER_AREA);
    cv::drawMarker(picture,{512,288},{223,221,214},cv::MARKER_CROSS,20,1,cv::LINE_AA);
    for(const auto& t:r.targets) {
        C color=t.pending()?gold:lime;
        P p=t.center*.8;
        int radius=cvRound(1.68*.8*cv::norm(t.lights.front()-t.center));
        cv::circle(picture,p,radius,color,2,cv::LINE_AA);
        for(auto light:t.lights) dot(picture,light*.8,2,white);
        cv::drawMarker(picture,p,color,cv::MARKER_CROSS,11,2,cv::LINE_AA);
    }
    box(picture,{15,16,190,36},ink);dot(picture,{35,34},5,c.valid?lime:gold);
    box(picture,{844,16,164,36},ink);
    if(s.done||paused) box(picture,{305,226,414,124},ink);
    cv::cvtColor(screen,labels.pixels,cv::COLOR_BGR2BGRA);
    auto text=[](int x,int y,S v,int sz=17,C col=ink,bool b=false,int align=0){labels.put(x,y,v,sz,col,b,align);};
    text(80,18,L"破晓视觉",26,white,true);text(217,23,L"能量机关  /  本地仿真",19,muted);
    text(490,24,L"ROBOMINI   2027",17,lime,true);
    text(920,23,s.red?L"红方":L"蓝方",18,white,true,1);
    text(1070,23,s.fire?L"自动击打":L"仅跟随",18,white,true,1);
    text(1216,23,L"重新开始",17,white,true,1);
    text(1350,23,s.done?L"再跑一轮":paused?L"继续":L"暂停",18,ink,true,1);
    for(int i=0;i<5;++i) text(buttons[i].x+buttons[i].width/2,101,names[i],18,s.practice==i?green:slate,s.practice==i,1);
    text(75,162,(s.red?L"红方  /  ":L"蓝方  /  ")+names[s.mode+1],16,white,true);
    text(950,162,L"SIM   "+fmt(s.frame/30.,2)+L" s",16,white,true,1);
    for(const auto& t:r.targets) {
        int x=std::clamp(cvRound(24+.8*t.center.x),70,1000);
        int y=cvRound(140+.8*(t.center.y-1.68*cv::norm(t.lights.front()-t.center)))-27;
        if(y>=148) text(x,y,t.pending()?L"待激活":L"已激活",16,t.pending()?gold:lime,true,1);
    }
    if(s.done||paused) {
        text(536,389,paused?L"仿真暂停":s.practice?L"本轮练习完成":L"四阶段联调完成",26,lime,true,1);
        text(536,440,L"本地测试   /   非赛事成绩",16,white,false,1);
    } else {
        if(s.event) text(48,660,s.event==3?L"超时换靶":(s.event==1?L"有效命中    ":L"未命中    ")+fmt(s.offset*1000,1)+L" mm",18,s.event==1?lime:gold,true);
        else if(s.flight>=0) text(48,660,L"乒乓球飞行中",17,gold,true);
        if(s.remaining>=0) text(1024,660,L"换靶  "+fmt(s.remaining,1)+L" s",17,white,false,2);
    }
    const double deg=180/CV_PI;
    const bool cleared=s.hits[s.mode]==5;
    text(48,734,L"视觉状态",16,muted);
    text(48,762,cleared?L"阶段完成":c.valid?L"已锁定":L"搜索中",24,cleared||c.valid?lime:gold,true);
    text(48,802,r.pose?L"重投影  "+fmt(r.pose->rms)+L" px":L"重投影  --",15,muted);
    auto angle=[&](int x,const S& name,double cur,double turn,double dest) {
        text(x,730,name+L"   当前 "+fmt(cur*deg,2,true)+L"°",16,muted);
        text(x,759,c.valid?L"需转  "+fmt(turn*deg,2,true)+L"°":L"需转  --",23,white,true);
        text(x,801,c.valid?L"补偿后指令  "+fmt(dest*deg,2,true)+L"°":L"补偿后指令  --",15,muted);
    };
    angle(302,L"偏航 Yaw",s.state.yaw,c.turnYaw,c.yaw);
    angle(563,L"俯仰 Pitch",s.state.pitch,c.turnPitch,c.pitch);
    text(821,734,L"相机深度",16,muted);text(821,762,r.pose?fmt(r.pose->t[2],3)+L" m":L"--",25,white,true);
    text(821,802,c.valid?L"估计角速  "+fmt(c.omega)+L" rad/s":L"估计角速  --",15,muted);
    text(1096,105,L"本地命中",17,slate,true);text(1392,104,L"模拟发球  "+std::to_wstring(s.shots),16,slate,false,2);
    int total=std::accumulate(s.hits.begin(),s.hits.end(),0);
    text(1094,135,std::to_wstring(total)+(s.practice?L" / 5":L" / 20"),32,ink,true);
    text(1392,150,L"局内分  "+std::to_wstring(s.score),17,green,true,2);
    for(int j=0;j<4;++j) {
        int y=205+j*43;
        text(1098,y,names[j+1],17,s.mode==j?green:slate,s.mode==j);
        text(1392,y,std::to_wstring(s.hits[j])+L"/5",16,ink,true,2);
    }
    text(1096,430,L"主场地俯视图",18,ink,true);text(1392,433,L"5.0 × 4.5 m",16,slate,false,2);
    text(1095,781,L"云台台高 310 mm",15,slate);text(1394,781,L"轨迹半径 350 mm",15,slate,false,2);
    text(1095,806,L"本地模型  ·  非 Gazebo 验收",15,green,true);
    GdiFlush();cv::cvtColor(labels.pixels,screen,cv::COLOR_BGRA2BGR);
    return screen;
}
}
