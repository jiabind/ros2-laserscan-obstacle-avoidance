#include <memory>
#include <cmath>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

class ObstacleAvoid : public rclcpp::Node
{
public:
    ObstacleAvoid() : Node("obstacle_avoid")
    {
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/cmd_vel",
            10
        );

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",
            10,
            std::bind(&ObstacleAvoid::scan_callback,this,std::placeholders::_1)
        );

        // timer_ = this->create_wall_timer(
        //     100ms,
        //     std::bind(&ObstacleStop::scan_callback)
        // ); 不需要定时器，因为/scan节点本身就会定时传回数据
    }

private:
    enum State
    {
        GO_STRAIGHT,
        TURN
    };

    State state_ = GO_STRAIGHT;


    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    // 是否检测到障碍物，记录前方最近位置
    bool obstacle_detected_ = false;
    double front_distance_ = 0.0;

    const double stop_distance_ = 1.5;
    const double forward_speed_ = 0.2;
    const double turn_speed_ = 0.2;
    const double target_angle_ = M_PI/6;

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = get_front_min_distance(msg);

        front_distance_ = min_distance;


        if(min_distance <= stop_distance_)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "angle_min=%.2f, angle_max=%.2f, front_distance=%.2f",
                msg->angle_min,
                msg->angle_max,
                min_distance
            );
            obstacle_detected_ = true;
            turn_left();
        }
        else
        {
            obstacle_detected_ = false;
            move_forward();
        }
    }

    double get_front_min_distance(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = msg->range_max;
        
        const double front_angle = 50.0 * M_PI / 180.0;

        for(size_t i = 0 ; i < msg->ranges.size() ; i++ )
        {
            double angle = msg->angle_min + i * msg->angle_increment;

            if (angle < -front_angle || angle > front_angle)
            {
                continue;
            }

            double distance = msg->ranges[i];

            if (!std::isfinite(distance))
            {
                continue;
            }

            if (distance < msg->range_min || distance > msg->range_max)
            {
                continue;
            }

            if(distance < min_distance)
            {
                min_distance = distance;
            }
            
        }
        return min_distance;
    }

    void publish_cmd(double linear, double angular)
    {
        geometry_msgs::msg::TwistStamped cmd;

        //说明：这条消息是什么时候发出来的。
        cmd.header.stamp = this->now();
        //说明：这条消息是基于哪个坐标系（这里是机器人自身坐标系“base_link”）定义的。
        cmd.header.frame_id = "base_link";

        cmd.twist.linear.x = linear;
        cmd.twist.angular.z = angular;

        cmd_pub_->publish(cmd);
    }

    void stop_robot()
    {
        publish_cmd(0.0 , 0.0);
        //state_ = TURN;
        
    }

    void turn_left()
    {
        
        publish_cmd(0.0 , turn_speed_);
        state_ = TURN;
    }



    void move_forward()
    {
        publish_cmd(forward_speed_ , 0.0);
        state_ = GO_STRAIGHT;
    }

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleAvoid>());
    rclcpp::shutdown();
    return 0;
}