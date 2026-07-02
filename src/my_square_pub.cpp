#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

using namespace std::chrono_literals;


class MinimalPublisher : public rclcpp::Node
{
public:
  MinimalPublisher()
  : Node("minimal_publisher"), state_(0), run_time_(0.0)
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    // topic为/cmd_vel 队列长度10
    timer_ = this->create_wall_timer(100ms,std::bind(&MinimalPublisher::timer_callback,this));
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  int state_;
  double run_time_;

  
void timer_callback()
{
    geometry_msgs::msg::TwistStamped msg;
    const double dt = 0.1;       // 定时器周期0.1s
    const double linear_vel = 0.2;    // 前进线速度 m/s
    const double angular_vel = 0.3;   // 转弯角速度 rad/s
    const double go_time = 4.0;       // 直行4秒
    const double turn_time = 5.23;    // 转90°用时：π/2/0.3≈5.23s

    run_time_ += dt;

    if(state_ == 0)
    {
        //状态0，直线前进
        msg.twist.linear.x = linear_vel;
        msg.twist.angular.z = 0.0;
        RCLCPP_INFO(this->get_logger(),"Going straight");
        //执行时间到，切转弯
        if(run_time_ >= go_time)
        {
            state_ = 1;
            run_time_ = 0.0;
        }
    }
    else
    {
        // 状态1：原地左转90度
        msg.twist.linear.x = 0.0;
        msg.twist.angular.z = angular_vel;
        RCLCPP_INFO(this->get_logger(), "Turning");
        // 转弯结束，切前进，走完4圈结束
        if(run_time_ >= turn_time)
        {
            state_ = 0;
            run_time_ = 0.0;
            static int cnt = 0;
            cnt++;
            if(cnt >=4)
            {
            // 四边走完，停止小车
                msg.twist.linear.x=0;
                msg.twist.angular.z=0;
                RCLCPP_INFO(this->get_logger(), "Square finished, stop robot");
            }
        }
    }
    publisher_->publish(msg);
}


};

int main()
{
    return 0;
}