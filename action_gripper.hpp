#ifndef ACTION_GRIPPER_HPP
#define ACTION_GRIPPER_HPP

#define SKY_KP 4.0
#define EARTH_KP 4.0
#define MUSTIKA_KP 1.0
#define KD 1.0

#define SKY_UP_TARGET -1.1
#define EARTH_UP_TARGET 0.0
#define MUSTIKA_UP_TARGET 0.0

#define SKY_DOWN_TARGET -2.4
#define EARTH_DOWN_TARGET 1.7
#define MUSTIKA_DOWN_TARGET 1.7

#define HOME_TARGET 0.0

#include <vector>
#include <cstdint>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "interfaces/action/gripper.hpp"
#include "interfaces/msg/serial.hpp"
#include "br_lib/can.hpp"
#include "br_lib/motor_mit.hpp"

bool waiting = false;

float tolerance = 0.02f;

bool reached = false;

bool seq_started = false;

bool change = false;



namespace grippers {
enum grippers
{
    UNKNOWN = 0,
    SKY,
    EARTH,
    MUSTIKA
};
}

namespace sky {
enum sky
{
    GRIP = 1,
    LIFT_UP = 2,
    LIFT_DOWN = 3,
    ROTATE = 4,
    RELEASE = 5,
    WAITING = 6,
    SLIDER_A = 7,
    SLIDER_B = 8,
    HOME = 9
};
}

namespace earth {
enum earth
{
    GRIP = 1,
    LIFT_UP = 2,
    LIFT_DOWN = 3,
    RELEASE = 4,
    WAITING =5,
    HOME = 6
};
}

namespace mustika {
enum mustika
{
    GRIP = 1,
    LIFT_UP = 2,
    LIFT_DOWN = 3,
    RELEASE = 4,
    WAITING = 5,
    SLIDER_A = 6,
    SLIDER_B = 7,
    HOME = 8
};
}

class gripper : public rclcpp::Node
{
private:
    rclcpp_action::Server<interfaces::action::Gripper>::SharedPtr serv_;

    std::shared_ptr<rclcpp_action::ServerGoalHandle<interfaces::action::Gripper>> goal_handle_;

    rclcpp::Publisher<interfaces::msg::Serial>::SharedPtr pub_;



    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr feedback_;

    interfaces::msg::Serial msg;
    int warmup_ticks_ = 0;

    bool seq_running = false;
    size_t current_index = 0;

    MotorMIT sky;
    MotorMIT earth;
    CAN_Bus can1;

    float sky_pose = 0.0f;
    float earth_pose = 0.0f;
    float mustika_pose = 0.0f;

    MotorFeedback sky_feedback;
    MotorFeedback earth_feedback;
    MotorFeedback mustika_feedback;

    std::vector<int32_t> states;

    int gripper_ ;
    bool global_home = false;
    bool reset_count = false;
    int time = 1000;

    
    int state = 0;
    float mustika_target = 0.0f;
    float sky_target = 0.0f;
    float earth_target = 0.0f;

    bool sky_running = false;
    bool earth_running = false;
    bool mustika_running = false;

    bool seq_finished = false;
    
public:
    gripper();

    void execute_();
    void call_global_home();
    void reset_msg();
    void finished_execution();
    void sky_gripper_states();
    void earth_gripper_states();
    void mustika_gripper_states();
    void count();
    void sleep(int n);
};

#endif