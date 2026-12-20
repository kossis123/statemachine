#include "action_gripper.hpp"

gripper::gripper()
    : Node("koshish"),
      sky(&can1, MOTOR_CG, 5, 0),
      earth(&can1, MOTOR_CG, 7, 0)
{
    if (!can1.init())
        RCLCPP_INFO(this->get_logger(), "can error");

    if (!sky.init())
        RCLCPP_INFO(this->get_logger(), "sky error");

    if (!earth.init())
        RCLCPP_INFO(this->get_logger(), "earth error");

    RCLCPP_INFO(this->get_logger(),"starting the server ");
    
    sky.set_ramp_profile(0.5f, 6.0f);
    earth.set_ramp_profile(1.0f, 6.0f);

    pub_ = this->create_publisher<interfaces::msg::Serial>(
        "/serial",
        10
    );
 
    serv_ = rclcpp_action::create_server<interfaces::action::Gripper>(
        this,
        "/gripper",

        [this](
            const rclcpp_action::GoalUUID &UUID,
            std::shared_ptr<const interfaces::action::Gripper::Goal> goal)
        {
            (void)UUID;
            (void)goal;
            seq_running = true;
            seq_finished = false;
            current_index = 0;

            sky_running = false;
            earth_running = false;
            mustika_running = false;
            waiting = false;
            change = false;
            reset_msg();
            
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        [this](
            std::shared_ptr<rclcpp_action::ServerGoalHandle<interfaces::action::Gripper>> goal_handle)
        {
            (void)goal_handle;

            RCLCPP_INFO(this->get_logger(), "canceling the goal");

            return rclcpp_action::CancelResponse::ACCEPT;
        },

        [this](
            std::shared_ptr<rclcpp_action::ServerGoalHandle<interfaces::action::Gripper>> goal_handle)
        {
            goal_handle_ = goal_handle;

            seq_running = true;
            seq_finished = false;
            current_index = 0;

            sky_running = false;
            earth_running = false;
            mustika_running = false;
            waiting = false;
            change = false;

            states = goal_handle->get_goal()->states;
            gripper_ = goal_handle->get_goal()->gripper;
            global_home = goal_handle->get_goal()->global_home;
            reset_count = goal_handle->get_goal()->reset_count;

            if (!states.empty())
                state = states[current_index];
        }
    );

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(5),
        [this]()
        {
            earth.update();
            sky.update();

            RCLCPP_INFO(this->get_logger(),"%d from timer ", sky_running);
            RCLCPP_INFO(this->get_logger(),"%d state ", state);

            if (seq_running && change)
            {
                change = false;

                sky_running = false;
                earth_running = false;
                mustika_running = false;

                if (current_index + 1 < states.size())
                {
                    current_index++;
                    state = states[current_index];
                }
                else
                {
                    seq_running = false;
                    seq_finished = true;
                }
            }

            if (seq_running)
            {
                if (global_home)
                {
                    call_global_home();
                    reset_msg();
                    seq_running = false;
                    seq_finished = true;
                }
                else if (reset_count)
                {
                    count();
                }
                else
                {
                    switch (gripper_)
                    {
                        case grippers::SKY:
                            sky_gripper_states();
                            break;

                        case grippers::EARTH:
                            earth_gripper_states();
                            break;

                        case grippers::MUSTIKA:
                            mustika_gripper_states();
                            break;

                        default:
                            break;
                    }

                    execute_();
                    reset_msg();
                }
            }

            else if (!sky_running && !earth_running && !mustika_running)
            {
                seq_finished = true;
            }

            finished_execution();

            if (warmup_ticks_ < 100)
                ++warmup_ticks_;
        }
    );

    feedback_ = this->create_wall_timer(
        std::chrono::milliseconds(3),
        [this]()
        {
            RCLCPP_INFO(this->get_logger(),"%d from feedback ", sky_running);

            sky_feedback = sky.read();
            mustika_feedback = sky.read();
            earth_feedback = earth.read();

            sky_pose = sky_feedback.pos;
            earth_pose = earth_feedback.pos;
            mustika_pose = mustika_feedback.pos;

            if (sky_running && fabs(sky_target - sky_pose) < tolerance)
            {

                sky_running = false;
                change = true;
            }

            if (earth_running && fabs(earth_target - earth_pose) < tolerance)
            {
                earth_running = false;
                change = true;
            }

            if (mustika_running && fabs(mustika_target - mustika_pose) < tolerance)
            {
                mustika_running = false;
                change = true;
            }

            auto feedback = std::make_shared<interfaces::action::Gripper::Feedback>();

            feedback->earth_feedback = earth_pose;
            feedback->sky_feedback = sky_pose;
            feedback->mustika_feedback = mustika_pose;

            if (goal_handle_ && seq_running)
                goal_handle_->publish_feedback(feedback);
        }
    );

    msg.sky_slider_piston_a = false;
    msg.sky_slider_piston_b = false;
    msg.sky_slider_grip = false;
    msg.sky_rotate = false;

    msg.earth_grip = false;
    msg.sky_grip_release = false;
    msg.earth_grip_release = false;
    msg.reset_count = false;
}

void gripper::execute_()
{
    if (sky_running && seq_running)
        sky.set_position(sky_target, SKY_KP, KD, false);

    else if (mustika_running && seq_running)
        sky.set_position(mustika_target, MUSTIKA_KP, KD, false);

    if (earth_running && seq_running)
        earth.set_position(earth_target, EARTH_KP, KD, false);
}

void gripper::finished_execution()
{
    if (seq_finished && goal_handle_)
    {
        auto result = std::make_shared<interfaces::action::Gripper::Result>();

        result->success = true;

        goal_handle_->succeed(result);

        goal_handle_.reset();

        seq_finished = false;
        seq_running = false;
        current_index = 0;
    }
}

void gripper::call_global_home()
{
    global_home = true;
}

void gripper::reset_msg()
{
    msg.sky_slider_piston_a = false;
    msg.sky_slider_piston_b = false;
    msg.sky_slider_grip = false;
    msg.sky_rotate = false;
    msg.earth_grip = false;
    msg.sky_grip_release = false;
    msg.earth_grip_release = false;
    msg.reset_count = false;
}

void gripper::sky_gripper_states()
{
    switch (state)
    {
        case sky::GRIP:
            msg.sky_slider_grip = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky slider command");
            break;

        case sky::LIFT_UP:
            if (warmup_ticks_ < 100)
                break;

            sky_running = true;
            sky_target = SKY_UP_TARGET;
            RCLCPP_INFO(this->get_logger(), "sky lift command");
            break;

        case sky::LIFT_DOWN:
            if (warmup_ticks_ < 100)
                break;

            sky_running = true;
            sky_target = SKY_DOWN_TARGET;
            RCLCPP_INFO(this->get_logger(), "sky lift down");
            break;

        case sky::ROTATE:
            msg.sky_rotate = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky rotation command");
            break;

        case sky::RELEASE:
            msg.sky_grip_release = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky grip release command");
            break;

        case sky::SLIDER_A:
            msg.sky_slider_piston_a = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky slider A command");
            break;

        case sky::SLIDER_B:
            msg.sky_slider_piston_b = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky slider B command");
            break;

        case sky::HOME:
            sky_running = true;
            sky_target = HOME_TARGET;
            RCLCPP_INFO(this->get_logger(),"returning to home");
            break;

        case sky::WAITING:
            waiting = true;
            break;

        default:
            break;
    }
}

void gripper::earth_gripper_states()
{
    switch (state)
    {
        case earth::GRIP:
            msg.earth_grip = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "earth grip command");
            break;

        case earth::LIFT_UP:
            if (warmup_ticks_ < 100)
                break;

            earth_running = true;
            earth_target = EARTH_UP_TARGET;
            RCLCPP_INFO(this->get_logger(), "earth lift command");
            break;

        case earth::LIFT_DOWN:
            if (warmup_ticks_ < 100)
                break;

            earth_running = true;
            earth_target = EARTH_DOWN_TARGET;
            RCLCPP_INFO(this->get_logger(), "earth lift down command");
            break;

        case earth::RELEASE:
            msg.earth_grip_release = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "earth grip release command");
            break;
        
        case earth::HOME:
            earth_running = true;
            earth_target = HOME_TARGET;
            RCLCPP_INFO(this->get_logger(),"returning to home");
            break;

        case earth::WAITING:
            waiting = true;
            break;

        default:
            break;
    }
}

void gripper::mustika_gripper_states()
{
    switch (state)
    {
        case mustika::GRIP:
            msg.sky_slider_grip = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "mustika grip command");
            break;

        case mustika::LIFT_UP:
            if (warmup_ticks_ < 100)
                break;

            mustika_running = true;
            mustika_target = MUSTIKA_UP_TARGET;
            RCLCPP_INFO(this->get_logger(), "mustika lift command");
            break;

        case mustika::LIFT_DOWN:
            if (warmup_ticks_ < 100)
                break;

            mustika_running = true;
            mustika_target = MUSTIKA_DOWN_TARGET;
            RCLCPP_INFO(this->get_logger(), "mustika lift down");
            break;

        case mustika::RELEASE:
            msg.sky_grip_release = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "mustika grip release command");
            break;

        case mustika::SLIDER_A:
            msg.sky_slider_piston_a = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky slider A command");
            break;

        case mustika::SLIDER_B:
            msg.sky_slider_piston_b = true;
            pub_->publish(msg);
            sleep(time);
            change = true;
            RCLCPP_INFO(this->get_logger(), "sky slider B command");
            break;
        
        case mustika::HOME:
            mustika_running = true;
            mustika_target = HOME_TARGET;
            RCLCPP_INFO(this->get_logger(),"returning to home");
            break;

        case mustika::WAITING:
            waiting = true;
            break;

        default:
            break;
    }
}

void gripper::count()
{
    msg.reset_count = true;
    pub_->publish(msg);
    seq_running = false;
    seq_finished = true;
    reset_msg();
}

void gripper::sleep(int n)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(n));
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<gripper>());

    rclcpp::shutdown();

    return 0;
}