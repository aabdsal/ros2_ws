#include <functional>
#include <memory>
#include <future>
#include <string>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "my_robot_interfaces/action/fibonnaci.hpp"

namespace action_cpp
{
    
    using Fibonnaci = my_robot_interfaces::action::Fibonnaci;
    using GoalHandleFibonnaci = rclcpp_action::ClientGoalHandle<Fibonnaci>;
    
    class ActionClient : public rclcpp::Node
    {
    private:
        rclcpp_action::Client<Fibonnaci>::SharedPtr client_ptr_;
        rclcpp::TimerBase::SharedPtr timer_;

    public:
    explicit ActionClient(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("fibonnaci_action_client", options)
    {
        this->client_ptr_ = rclcpp_action::create_client<Fibonnaci>(
            this,
            "fibonnaci"
        );
        
        auto timer_callback_lamba = [this](){return this->send_goal();};
        
        this->timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500),
            timer_callback_lamba
        );

    }

    void send_goal()
    {
        using namespace std::placeholders;

        this->timer_->cancel();

        if(!this->client_ptr_->wait_for_action_server())
        {
            RCLCPP_ERROR(this->get_logger(), "Action server not available while waiting");
            rclcpp::shutdown();
        }

        auto goal_msg = Fibonnaci::Goal();
        goal_msg.order = 10; 
        
        RCLCPP_INFO(this->get_logger(), "Sending goal");

        auto send_goal_options = rclcpp_action::Client<Fibonnaci>::SendGoalOptions();

        send_goal_options.goal_response_callback = [this](const GoalHandleFibonnaci::SharedPtr &goal_handle)
        {
            if(!goal_handle)
            {
                RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
            }

        };

        send_goal_options.feedback_callback = [this](
            const GoalHandleFibonnaci::SharedPtr,
            const std::shared_ptr<const Fibonnaci::Feedback> feedback)
        {
            std::stringstream ss;
            ss << "Next number in sequence received";

            for(auto number : feedback->partial_sequence)
            {
                ss << number << " ";
            }
            RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
        };

        send_goal_options.result_callback = [this](
            const GoalHandleFibonnaci::WrappedResult &result
        )
        {
            switch (result.code)
            {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    break;                
                case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
                    break;
                case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
                    break;
                default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                    break;
            }

            std::stringstream ss;
            ss << "Result received: ";

            for(auto number : result.result->sequence)
            {
                ss << number << "";
            }

            RCLCPP_INFO(this->get_logger(), "%s",ss.str().c_str());
            rclcpp::shutdown();
        };

        this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }
    };
}

RCLCPP_COMPONENTS_REGISTER_NODE(action_cpp::ActionClient)