#include "hero_chassis_controller/hero_chassis_controller.h"
#include <pluginlib/class_list_macros.h>

namespace hero_chassis_controller {

bool HeroChassisController::init(hardware_interface::EffortJointInterface *effort_joint_interface,
                                   ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) {
    
    front_left_joint_ = effort_joint_interface->getHandle("left_front_wheel_joint");
    front_right_joint_ = effort_joint_interface->getHandle("right_front_wheel_joint");
    back_left_joint_ = effort_joint_interface->getHandle("left_back_wheel_joint");
    back_right_joint_ = effort_joint_interface->getHandle("right_back_wheel_joint");

    ros::NodeHandle pid_nh(controller_nh, "pid");

    ros::NodeHandle fl_nh(pid_nh, "front_left"); 
    pid_front_left_.init(fl_nh);

    ros::NodeHandle fr_nh(pid_nh, "front_right");
    pid_front_right_.init(fr_nh);

    ros::NodeHandle bl_nh(pid_nh, "back_left");
    pid_back_left_.init(bl_nh);

    ros::NodeHandle br_nh(pid_nh, "back_right");
    pid_back_right_.init(br_nh);

    target_vel_fl_.writeFromNonRT(0.0);
    target_vel_fr_.writeFromNonRT(0.0);
    target_vel_bl_.writeFromNonRT(0.0);
    target_vel_br_.writeFromNonRT(0.0);

    wheel_radius_ = 0.07625; // 轮子半径 (m)
    track_width_ = 0.48;     // 左右轮距 (m)
    wheelbase_ = 0.32;       // 前后轴距 (m)
    max_effort_ = 10.0;      // 力矩限制

    cmd_vel_sub_ = controller_nh.subscribe("/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
    
    geometry_msgs::Twist init_twist;
    init_twist.linear.x = 0;
    init_twist.linear.y = 0;
    init_twist.angular.z = 0;
    cmd_vel_buffer_.writeFromNonRT(init_twist);

    //初始化滤波器
    ros::NodeHandle filter_nh(controller_nh,"filter");

    filter_nh.param<double>("alpha_fl",a_fl_,0.0);
    filter_nh.param<double>("alpha_fr",a_fr_,0.0);
    filter_nh.param<double>("alpha_bl",a_bl_,0.0);
    filter_nh.param<double>("alpha_br",a_br_,0.0);

    return true;
}

void HeroChassisController::starting(const ros::Time &time) {
    pid_front_left_.reset();
    pid_front_right_.reset();
    pid_back_left_.reset();
    pid_back_right_.reset();
}

void HeroChassisController::stopping(const ros::Time &time) {
    front_left_joint_.setCommand(0.0);
    front_right_joint_.setCommand(0.0);
    back_left_joint_.setCommand(0.0);
    back_right_joint_.setCommand(0.0);
}

// 键盘指令回调函数
void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist& msg) {
    cmd_vel_buffer_.writeFromNonRT(msg);
}

void HeroChassisController::update(const ros::Time &time, const ros::Duration &period) {

    geometry_msgs::Twist cmd_vel = *(cmd_vel_buffer_.readFromRT());

    double Vx = cmd_vel.linear.x;
    double Vy = cmd_vel.linear.y;
    double Wz = cmd_vel.angular.z;

    double Lx = track_width_ / 2.0;
    double Ly = wheelbase_ / 2.0;
    double L = Lx + Ly; // 中心到轮子的曼哈顿距离

    // 根据vx,vy,wz 计算四个轮子的期望线速度
    double v_fl = Vx - Vy - L * Wz;
    double v_fr = Vx + Vy + L * Wz;
    double v_bl = Vx + Vy - L * Wz;
    double v_br = Vx - Vy + L * Wz;

    // 将线速度转换为角速度
    double target_vel_fl = v_fl / wheel_radius_;
    double target_vel_fr = v_fr / wheel_radius_;
    double target_vel_bl = v_bl / wheel_radius_;
    double target_vel_br = v_br / wheel_radius_;

    // 获取实际速度
    double current_vel_fl = front_left_joint_.getVelocity();
    double current_vel_fr = front_right_joint_.getVelocity();
    double current_vel_bl = back_left_joint_.getVelocity();
    double current_vel_br = back_right_joint_.getVelocity();

    //对反馈转速进行一价低通滤波
    filter_v_fl_ = a_fl_ * current_vel_fl + (1-a_fl_) * filter_v_fl_;
    filter_v_fr_ = a_fr_ * current_vel_fr + (1-a_fr_) * filter_v_fr_;
    filter_v_bl_ = a_bl_ * current_vel_bl + (1-a_bl_) * filter_v_bl_;
    filter_v_br_ = a_br_ * current_vel_br + (1-a_br_) * filter_v_br_;

    double error_fl = target_vel_fl - filter_v_fl_;
    double error_fr = target_vel_fr - filter_v_fr_;
    double error_bl = target_vel_bl - filter_v_bl_;
    double error_br = target_vel_br - filter_v_br_;

    double effort_fl = pid_front_left_.computeCommand(error_fl, period);
    double effort_fr = pid_front_right_.computeCommand(error_fr, period);
    double effort_bl = pid_back_left_.computeCommand(error_bl, period);
    double effort_br = pid_back_right_.computeCommand(error_br, period);

    // 安全限幅
    if (effort_fl > max_effort_) effort_fl = max_effort_; else if (effort_fl < -max_effort_) effort_fl = -max_effort_;
    if (effort_fr > max_effort_) effort_fr = max_effort_; else if (effort_fr < -max_effort_) effort_fr = -max_effort_;
    if (effort_bl > max_effort_) effort_bl = max_effort_; else if (effort_bl < -max_effort_) effort_bl = -max_effort_;
    if (effort_br > max_effort_) effort_br = max_effort_; else if (effort_br < -max_effort_) effort_br = -max_effort_;

    // 下发力矩
    front_left_joint_.setCommand(effort_fl);
    front_right_joint_.setCommand(effort_fr);
    back_left_joint_.setCommand(effort_bl);
    back_right_joint_.setCommand(effort_br);
}
 // namespace hero_chassis_controller
}
// 导出插件
PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController, controller_interface::ControllerBase)