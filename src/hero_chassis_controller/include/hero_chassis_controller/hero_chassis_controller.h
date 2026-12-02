#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <control_toolbox/pid.h>
#include <realtime_tools/realtime_buffer.h>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

namespace hero_chassis_controller {

class HeroChassisController : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
public:
    HeroChassisController() = default;
    ~HeroChassisController() override = default;

    bool init(hardware_interface::EffortJointInterface *effort_joint_interface,
              ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) override;

    void update(const ros::Time &time, const ros::Duration &period) override;

    void stopping(const ros::Time &time) override;
    void starting(const ros::Time &time) override;

    void cmdVelCallback(const geometry_msgs::Twist& msg);

private:
    hardware_interface::JointHandle front_left_joint_;
    hardware_interface::JointHandle front_right_joint_;
    hardware_interface::JointHandle back_left_joint_;
    hardware_interface::JointHandle back_right_joint_;

    control_toolbox::Pid pid_front_left_;
    control_toolbox::Pid pid_front_right_;
    control_toolbox::Pid pid_back_left_;
    control_toolbox::Pid pid_back_right_;

    realtime_tools::RealtimeBuffer<double> target_vel_fl_;
    realtime_tools::RealtimeBuffer<double> target_vel_fr_;
    realtime_tools::RealtimeBuffer<double> target_vel_bl_;
    realtime_tools::RealtimeBuffer<double> target_vel_br_;

    // 键盘控制话题订阅者
    ros::Subscriber cmd_vel_sub_;

    realtime_tools::RealtimeBuffer<geometry_msgs::Twist> cmd_vel_buffer_;
    
    // 物理参数
    double wheel_radius_;
    double track_width_;
    double wheelbase_;
    double max_effort_;

    //滤波器
    //参数
    double a_fl_;
    double a_fr_;
    double a_bl_;
    double a_br_;

    //滤波速度
    double filter_v_fl_ = 0.0;
    double filter_v_fr_ = 0.0;
    double filter_v_bl_ = 0.0;
    double filter_v_br_ = 0.0;
};

} // namespace hero_chassis_controller

#endif // HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H