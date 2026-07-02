#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

using namespace std::chrono_literals;

class OdomSquare : public rclcpp::Node
{
public:
    OdomSquare() : Node("odom_square")
    {
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom",
            10,
            std::bind(&OdomSquare::odom_callback, this, std::placeholders::_1)
        );

        timer_ = this->create_wall_timer(
            100ms,//引用命名空间 std::chrono_literals后 100ms 等价于 std::chrono::milliseconds(100)
            std::bind(&OdomSquare::control_loop, this)
        );

        RCLCPP_INFO(this->get_logger(), "Odom square node started.");
    }

private:
    enum State
    {
        GO_STRAIGHT,
        TURN,
        FINISH
    };

    State state_ = GO_STRAIGHT;

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    double current_x_ = 0.0;
    double current_y_ = 0.0;
    double current_yaw_ = 0.0;

    double start_x_ = 0.0;
    double start_y_ = 0.0;
    double start_yaw_ = 0.0;

    bool odom_received_ = false;
    bool state_initialized_ = false;

    int edge_count_ = 0;

    const double target_distance_ = 0.8;
    const double target_angle_ = M_PI / 2.0;

    const double linear_speed_ = 0.2;
    const double angular_speed_ = 0.3;

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        auto q = msg->pose.pose.orientation;

        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);

        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        odom_received_ = true;
    }

    double normalize_angle(double angle)
    {
        while (angle > M_PI)
        {
            angle -= 2.0 * M_PI;
        }

        while (angle < -M_PI)
        {
            angle += 2.0 * M_PI;
        }

        return angle;
    }

    double get_distance()
    {
        double dx = current_x_ - start_x_;
        double dy = current_y_ - start_y_;
        return std::sqrt(dx * dx + dy * dy);
    }

    double get_turned_angle()
    {
        return std::fabs(normalize_angle(current_yaw_ - start_yaw_)); //fabs 平方根
    }

    void publish_cmd(double linear, double angular)
    {
        geometry_msgs::msg::TwistStamped cmd;

        cmd.header.stamp = this->now();
        cmd.header.frame_id = "base_link";

        cmd.twist.linear.x = linear;
        cmd.twist.angular.z = angular;

        cmd_pub_->publish(cmd);
    }

    void control_loop()
    {
        if (!odom_received_)
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for /odom...");
            return;
        }

        if (state_ == FINISH)
        {
            publish_cmd(0.0, 0.0);
            return;
        }

        if (!state_initialized_)
        {
            start_x_ = current_x_;
            start_y_ = current_y_;
            start_yaw_ = current_yaw_;
            state_initialized_ = true;
        }

        if (state_ == GO_STRAIGHT)
        {
            double distance = get_distance();

            RCLCPP_INFO(this->get_logger(), "Going straight, distance = %.2f", distance);

            if (distance < target_distance_)
            {
                publish_cmd(linear_speed_, 0.0);
            }
            else
            {
                publish_cmd(0.0, 0.0);

                state_ = TURN;
                state_initialized_ = false;

                RCLCPP_INFO(this->get_logger(), "Straight finished, start turning.");
            }
        }
        else if (state_ == TURN)
        {
            double turned_angle = get_turned_angle();

            RCLCPP_INFO(this->get_logger(), "Turning, angle = %.2f", turned_angle);

            if (turned_angle < target_angle_)
            {
                publish_cmd(0.0, angular_speed_);
            }
            else
            {
                publish_cmd(0.0, 0.0);

                edge_count_++;

                RCLCPP_INFO(this->get_logger(), "Turn finished. Edge count = %d", edge_count_);

                if (edge_count_ >= 4)
                {
                    state_ = FINISH;
                    RCLCPP_INFO(this->get_logger(), "Square finished.");
                }
                else
                {
                    state_ = GO_STRAIGHT;
                }

                state_initialized_ = false;
            }
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomSquare>());
    rclcpp::shutdown();
    return 0;
}