// Gazebo table-tennis simulation only. No physical device interfaces.
#include "vision.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>
#include <cmath>

using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using Feedback=robomini_interfaces::msg::GimbalToVision;
using Output=robomini_interfaces::msg::VisionToGimbal;

class SimNode final : public rclcpp::Node {
    rclcpp::Subscription<Image>::SharedPtr images;
    rclcpp::Subscription<Info>::SharedPtr intrinsics;
    rclcpp::Subscription<Feedback>::SharedPtr feedback;
    rclcpp::Publisher<Output>::SharedPtr pub;
    rclcpp::Publisher<Image>::SharedPtr debug;
    dawn::State state;
    dawn::Tracker tracker;
    Info::ConstSharedPtr info;
    double lastState=-1,lastRequest=-1,previous=-1,delay;
    bool simulateHits,show;
    std::string side;
public:
    SimNode():Node("dawn_vision") {
        side=declare_parameter<std::string>("side","blue");
        if(side!="red" && side!="blue") throw std::invalid_argument("side must be blue or red");
        simulateHits=declare_parameter<bool>("simulate_hits",false);
        show=declare_parameter<bool>("show",false);
        delay=declare_parameter<double>("delay",0.035);
        if(!std::isfinite(delay)||delay<0||delay>0.3) throw std::invalid_argument("bad delay");
        auto qos=rclcpp::SensorDataQoS().keep_last(1);
        pub=create_publisher<Output>("/vision_to_gimbal",1);
        debug=create_publisher<Image>("/dawn/annotated",qos);
        feedback=create_subscription<Feedback>("/gimbal_to_vision",qos,[this](Feedback::ConstSharedPtr msg){
            state={msg->yaw,msg->pitch,msg->bullet_speed};lastState=now().seconds();
        });
        intrinsics=create_subscription<Info>("/camera/camera_info",qos,[this](Info::ConstSharedPtr msg){info=msg;});
        images=create_subscription<Image>("/camera/image_raw",qos,[this](Image::SharedPtr msg){process(msg);});
    }
private:
    void process(Image::SharedPtr msg) {
        double t=rclcpp::Time(msg->header.stamp).seconds();
        double stamp=now().seconds();
        if(t<previous) {tracker={};lastRequest=-1;}
        if(t==previous) return;
        previous=t;
        if(!get_parameter("use_sim_time").as_bool() || t<=0 || stamp-lastState>0.20 || lastState<0 ||
           stamp<lastState || std::abs(stamp-t)>0.20) {
            tracker={};
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Waiting for simulation clock and fresh feedback");
            return;
        }
        if((msg->encoding!="rgb8" && msg->encoding!="bgr8") || !msg->width || !msg->height ||
           msg->step<3*msg->width || msg->data.size()<size_t(msg->step)*msg->height) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Expected rgb8/bgr8 camera image");return;
        }
        cv::Mat frame(msg->height,msg->width,CV_8UC3,msg->data.data(),msg->step);
        if(msg->encoding=="rgb8") cv::cvtColor(frame,frame,cv::COLOR_RGB2BGR);
        auto k=dawn::Camera::sim(frame.cols,frame.rows);
        if(info && info->width==msg->width && info->height==msg->height && info->k[0]>0 && info->k[4]>0)
            k={info->k[0],info->k[4],info->k[2],info->k[5]};
        auto r=dawn::detect(frame,k,side);
        auto c=tracker.update(r,k,state,t,delay);
        Output out;
        out.mode=1; out.yaw=c.yaw; out.pitch=c.pitch;
        if(simulateHits && c.ready && t-lastRequest>=0.42 && std::abs(stamp-t)<0.09) {
            out.mode=2;lastRequest=t;
        }
        pub->publish(out);
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"lock=%d yaw=%.3f pitch=%.3f omega=%.3f",int(c.valid),c.yaw,c.pitch,c.omega);
        if(show || debug->get_subscription_count()) {
            dawn::annotate(frame,r);
            const double deg=180/CV_PI;
            const std::string line=c.valid?cv::format("SIM  turn Y/P %+.2f %+.2f deg    goal %+.2f %+.2f deg    mode %d",
                c.turnYaw*deg,c.turnPitch*deg,c.yaw*deg,c.pitch*deg,int(out.mode)):"SIM  no valid turn";
            cv::putText(frame,line,{8,28},0,0.62,{20,230,255},2);
            if(show) {cv::imshow("Dawn / Gazebo",frame); if(cv::waitKey(1)==27) rclcpp::shutdown();}
            if(debug->get_subscription_count()) {
                Image vis; vis.header=msg->header;vis.width=frame.cols;vis.height=frame.rows;
                vis.step=frame.cols*3;vis.encoding="bgr8";vis.data.resize(size_t(vis.step)*vis.height);
                cv::Mat dst(frame.size(),frame.type(),vis.data.data());frame.copyTo(dst);debug->publish(vis);
            }
        }
    }
};
int main(int argc,char** argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<SimNode>());
    if(rclcpp::ok()) rclcpp::shutdown();
}
