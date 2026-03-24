#pragma once

#include "user_command_interface.h"
#include "custom_types.h"
#include <cstdio>
#include <functional>
#include <thread>
#include <mutex>

// 引入 ROS 头文件
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>

using namespace interface;
using namespace types;

class KeyboardInterface : public UserCommandInterface
{
private:
    UserCommand usr_cmd_;
    bool start_thread_flag_;
    std::thread kb_thread_;
    std::mutex mtx_;  // 保护 usr_cmd_，防止主循环和 ROS 回调线程冲突
    
    // ROS 成员
    std::unique_ptr<ros::NodeHandle> nh_;
    ros::Subscriber cmd_vel_sub_;
    ros::Subscriber state_cmd_sub_;

    double forward_time_record_ = 0;
    double side_time_record_ = 0;
    double turnning_time_record_ = 0;

    void ClipNumber(float &num, float low, float up){
        if(low > up) std::cerr << "error clip" << std::endl;
        if(num < low) num = low;
        if(num > up) num = up;
    }

    double GetCurrentTimeStamp(){
        static timespec startup_timestamp;
        timespec now_timestamp;
        if (startup_timestamp.tv_sec + startup_timestamp.tv_nsec == 0) {
            clock_gettime(CLOCK_MONOTONIC,&startup_timestamp);
        }
        clock_gettime(CLOCK_MONOTONIC,&now_timestamp);
        return (now_timestamp.tv_sec-startup_timestamp.tv_sec)*1e3 
            + (now_timestamp.tv_nsec-startup_timestamp.tv_nsec)/1e6;
    }

    // ========== ROS 回调函数 ==========
    void CmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        
        usr_cmd_.forward_vel_scale = msg->linear.x;
        usr_cmd_.side_vel_scale = msg->linear.y;
        usr_cmd_.turnning_vel_scale = msg->angular.z;

        // 更新接收时间戳
        double current_time = GetCurrentTimeStamp();
        forward_time_record_ = current_time;
        side_time_record_ = current_time;
        turnning_time_record_ = current_time;
    }

    void StateCmdCallback(const std_msgs::String::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        std::string cmd = msg->data;
        
        if(cmd == "r") {
            usr_cmd_.target_mode = int(RobotMotionState::JointDamping);
        } else if(cmd == "z") {
            if(msfb_.current_state == RobotMotionState::WaitingForStand)
                usr_cmd_.target_mode = int(RobotMotionState::StandingUp);
        } else if(cmd == "c") {
            if(msfb_.current_state == RobotMotionState::StandingUp)
                usr_cmd_.target_mode = int(RobotMotionState::RLControlMode);
        }
    }

public:
    KeyboardInterface(){
        std::memset(&usr_cmd_, 0, sizeof(usr_cmd_));
        std::cout << "Using ROS Command Interface" << std::endl;
        
        // 隐式初始化 ROS，不侵入 main.cpp
        if (!ros::isInitialized()) {
            int argc = 0;
            char **argv = nullptr;
            // NoSigintHandler 保留原有的 Ctrl+C 退出逻辑
            ros::init(argc, argv, "lite3_rl_controller", ros::init_options::NoSigintHandler); 
        }
        
        nh_ = std::make_unique<ros::NodeHandle>();
        
        cmd_vel_sub_ = nh_->subscribe("/cmd_vel", 1, &KeyboardInterface::CmdVelCallback, this);
        state_cmd_sub_ = nh_->subscribe("/robot_state_cmd", 1, &KeyboardInterface::StateCmdCallback, this);
    }
    
    ~KeyboardInterface(){}

    virtual void Start(){
        start_thread_flag_ = true;
        kb_thread_ = std::thread(std::bind(&KeyboardInterface::Run, this));
    }
    
    virtual void Stop(){
        start_thread_flag_ = false;
        if(kb_thread_.joinable()) kb_thread_.join();
    }
    
    virtual UserCommand GetUserCommand() override {
        std::lock_guard<std::mutex> lock(mtx_);
        return usr_cmd_;
    }

    virtual void SetMotionStateFeedback(const MotionStateFeedback& msfb){
        std::lock_guard<std::mutex> lock(mtx_);
        msfb_ = msfb;
    }

    // ========== 改造后的 Run 线程 ==========
    void Run(){
        std::cout << "Start ROS Listening Thread" << std::endl;
        ros::Rate rate(100); // 设置 100Hz 循环频率
        
        forward_time_record_ = GetCurrentTimeStamp();
        side_time_record_ = GetCurrentTimeStamp();
        turnning_time_record_ = GetCurrentTimeStamp();

        while (start_thread_flag_ && ros::ok()) {
            // 处理 ROS 回调队列
            ros::spinOnce(); 

            double current_time = GetCurrentTimeStamp();
            
            {
                std::lock_guard<std::mutex> lock(mtx_);
                
                // 超时清零逻辑：超过 300ms 没收到话题消息就减速归零
                if(current_time - forward_time_record_ > 300.) {
                    usr_cmd_.forward_vel_scale = 0;
                }
                if(current_time - side_time_record_ > 300.) {
                    usr_cmd_.side_vel_scale = 0;
                }
                if(current_time - turnning_time_record_ > 300.) {
                    usr_cmd_.turnning_vel_scale = 0;
                }

                ClipNumber(usr_cmd_.forward_vel_scale, -1., 1.);
                ClipNumber(usr_cmd_.side_vel_scale, -1., 1.);
                ClipNumber(usr_cmd_.turnning_vel_scale, -1., 1.);
            }

            rate.sleep();
        }
    }
};