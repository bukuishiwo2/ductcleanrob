#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using std::placeholders::_1;

class NavCommander : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    NavCommander()
    : Node("nav_commander"), goal_handle_(nullptr)
    {
        this->declare_parameter("init_pose_position_x", 0.0);
        this->declare_parameter("init_pose_position_y", 0.0);
        this->declare_parameter("init_pose_orientation_z", 0.0);
        this->declare_parameter("init_pose_orientation_w", 0.0);
        this->declare_parameter("goal_pose_position_x", 0.0);
        this->declare_parameter("goal_pose_position_y", 0.0);
        this->declare_parameter("goal_pose_orientation_z", 0.0);
        this->declare_parameter("goal_pose_orientation_w", 0.0);

        this->declare_parameter("automatic_topic", "/output/sbus/cmd_car_automatic");
        this->declare_parameter("target_topic", "/output/sbus/target_point");
        this->declare_parameter("origin_topic", "/output/sbus/origin_point");
        this->declare_parameter("robot_pose_topic", "/robot_pose");

        this->get_parameter("init_pose_position_x", init_pose_position_x_);
        this->get_parameter("init_pose_position_y", init_pose_position_y_);
        this->get_parameter("init_pose_orientation_z", init_pose_orientation_z_);
        this->get_parameter("init_pose_orientation_w", init_pose_orientation_w_);
        this->get_parameter("goal_pose_position_x", goal_pose_position_x_);
        this->get_parameter("goal_pose_position_y", goal_pose_position_y_);
        this->get_parameter("goal_pose_orientation_z", goal_pose_orientation_z_);
        this->get_parameter("goal_pose_orientation_w", goal_pose_orientation_w_);

        this->get_parameter("automatic_topic", automatic_topic_);
        this->get_parameter("target_topic", target_topic_);
        this->get_parameter("origin_topic", origin_topic_);
        this->get_parameter("robot_pose_topic", robot_pose_topic_);


        action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        initial_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

        robot_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            robot_pose_topic_, 10, std::bind(&NavCommander::robotPoseCallback, this, _1));

        auto_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            automatic_topic_, 10, std::bind(&NavCommander::autoCallback, this, _1));

        target_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            target_topic_, 10, std::bind(&NavCommander::targetCallback, this, _1));

        origin_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            origin_topic_, 10, std::bind(&NavCommander::originCallback, this, _1));
    }

private:
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    GoalHandleNavigate::SharedPtr goal_handle_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr target_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr origin_sub_;

    geometry_msgs::msg::PoseStamped current_pose_;

    float init_pose_position_x_=0.;
    float init_pose_position_y_=0.;
    float init_pose_orientation_z_=0.;
    float init_pose_orientation_w_=0.;
    float goal_pose_position_x_=0.;
    float goal_pose_position_y_=0.;
    float goal_pose_orientation_z_=0.;
    float goal_pose_orientation_w_=0.;

    std::string automatic_topic_, target_topic_, origin_topic_, robot_pose_topic_;

    void robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        current_pose_ = *msg;
    }

    void autoCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg->data) {
            RCLCPP_INFO(this->get_logger(), "❌ 自动驾驶关闭，尝试取消导航...");
            cancelGoal();
        }
    }

    void targetCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            geometry_msgs::msg::PoseWithCovarianceStamped init_pose;
            init_pose.header.frame_id = "map";
            init_pose.pose.pose.position.x = init_pose_position_x_;
            init_pose.pose.pose.position.y = init_pose_position_y_;
            init_pose.pose.pose.orientation.z = init_pose_orientation_z_;
            init_pose.pose.pose.orientation.w = init_pose_orientation_w_;
            initial_pub_->publish(init_pose);
            rclcpp::sleep_for(std::chrono::seconds(1));

            geometry_msgs::msg::PoseStamped goal_pose;
            goal_pose.header.frame_id = "map";
            goal_pose.pose.position.x = goal_pose_position_x_;
            goal_pose.pose.position.y = goal_pose_position_y_;
            goal_pose.pose.orientation.z = goal_pose_orientation_z_;
            goal_pose.pose.orientation.w = goal_pose_orientation_w_;
            sendGoal(goal_pose);
        }
    }

    void originCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            geometry_msgs::msg::PoseStamped goal_pose;
            goal_pose.header.frame_id = "map";
            goal_pose.pose.position.x = init_pose_position_x_;
            goal_pose.pose.position.y = init_pose_position_y_;
            goal_pose.pose.orientation.z = (init_pose_orientation_w_*1)+(init_pose_orientation_z_*0);
            goal_pose.pose.orientation.w = (init_pose_orientation_w_*0)-(init_pose_orientation_z_*1);
            sendGoal(goal_pose);
        }
    }

    void sendGoal(const geometry_msgs::msg::PoseStamped & pose) {
        if (!action_client_->wait_for_action_server(std::chrono::seconds(2))) {
            RCLCPP_ERROR(this->get_logger(), "导航服务未响应！");
            return;
        }

        NavigateToPose::Goal goal;
        goal.pose = pose;

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            [this](GoalHandleNavigate::SharedPtr handle) {
                if (!handle) {
                    RCLCPP_WARN(this->get_logger(), "目标被拒绝！");
                } else {
                    RCLCPP_INFO(this->get_logger(), "✅ 导航目标已被接受！");
                    goal_handle_ = handle;
                }
            };

        action_client_->async_send_goal(goal, send_goal_options);
    }

    void cancelGoal() {
        if (goal_handle_) {
            auto cancel_future = action_client_->async_cancel_goal(goal_handle_);
            cancel_future.wait();
            RCLCPP_INFO(this->get_logger(), "🛑 导航任务取消完成！");
            goal_handle_.reset();
        } else {
            RCLCPP_INFO(this->get_logger(), "⚠️ 没有活动导航任务！");
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavCommander>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
