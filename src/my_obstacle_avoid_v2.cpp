// ObstacleAvoid V2
// 功能基本完成
// 仍存在偶发摇摆和局部碰撞
// 暂不继续优化

// 空间滤波 count
// -> 过滤单个异常激光点
// 状态机
// -> 防止左右方向反复切换
// 滞回控制
// -> 防止前进和转弯在阈值附近反复切换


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
        //参数名称 参数类型 默认值
        forward_speed_ = 
            this->declare_parameter<double>("forward_speed",0.2);

        turn_speed_ = 
            this->declare_parameter<double>("turn_speed",0.2);

        max_turn_time_ =
            this->declare_parameter<double>("max_turn_time", 2.0);

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/cmd_vel",
            10
        );

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",
            10,
            std::bind(&ObstacleAvoid::scan_callback,this,std::placeholders::_1)
        );
    }

private:

    enum State
    {
        GO_STRAIGHT,
        STOP,
        TURN_LEFT,
        TURN_RIGHT,
        STOPPED
    };

    State state_ = GO_STRAIGHT;



    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    rclcpp::Time turn_start_time_;

    double max_turn_time_;

    const double stop_distance_ = 0.3;
    const double clear_distance_ = 0.5;
    const double side_clear_distance_ = 0.1;

    double forward_speed_ ;
    double turn_speed_;

    const double front_angle = 15.0 * M_PI / 180.0;
    const double left_angle_min = 15.0 * M_PI / 180.0; 
    const double left_angle_max = 60.0 * M_PI / 180.0; 
    const double right_angle_min = -60.0 * M_PI / 180.0; 
    const double right_angle_max = -15.0 * M_PI / 180.0; 

    //帧数计数器，3帧以上才算有，选取时间滤波的方式
    int obstacle_count_ = 0;
    const int obstacle_confirm_count_ = 3;
    
    //空间滤波，连续3个点探测到障碍物
    bool obstacle_detected = false;
    int consecutive_count = 0;

    //有效数据计数器
    int valid_count = 0;

    void scan_callback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {

        // 每一帧重新进行空间滤波
        obstacle_detected = false;
        consecutive_count = 0;


        //判断有效数据
        valid_count = 0;
        double front_min_distance = get_front_min_distance(msg);
        bool front_valid = valid_count > 0;

        valid_count = 0;
        double left_min_distance = get_left_min_distance(msg);
        bool left_valid = valid_count > 0;

        valid_count = 0;
        double right_min_distance = get_right_min_distance(msg);
        bool right_valid = valid_count > 0;

        if (!front_valid || !left_valid || !right_valid)
        {
            temp_stop();

            RCLCPP_WARN(
                this->get_logger(),
                "Invalid scan sector: front=%d, left=%d, right=%d",
                front_valid,
                left_valid,
                right_valid
            );

            return;
        }


        

        if(state_ == GO_STRAIGHT)
        {

            if(front_min_distance <= stop_distance_ )
            {
                temp_stop();

                if (obstacle_detected)
                {
                    obstacle_count_++;
                }
                else
                {
                    obstacle_count_ = 0;
                }

                
                if(obstacle_count_ >= obstacle_confirm_count_ )
                {
                    if( left_min_distance > right_min_distance )
                    {
                        RCLCPP_INFO(
                            this->get_logger(),
                            "GO_STRAIGHT -> TURN_LEFT , Left: %.2f, Front: %.2f, Right: %.2f",
                            left_min_distance,
                            front_min_distance,
                            right_min_distance
                        );
                        turn_left();                        
                    }
                    else
                    {
                        RCLCPP_INFO(
                            this->get_logger(),
                            "GO_STRAIGHT -> TURN_RIGHT , Left: %.2f, Front: %.2f, Right: %.2f",
                            left_min_distance,
                            front_min_distance,
                            right_min_distance
                        );
                        turn_right();
                    }
                    turn_start_time_ = this->now();
                }
            }
            else
            {
                obstacle_count_ = 0;
                move_forward();
            }

        }
        else if(state_ == TURN_LEFT)
        {
            //先判断是否超时，在判断是否继续运行
            double turn_elapsed_time = (this->now() - turn_start_time_).seconds();
            if (turn_elapsed_time > max_turn_time_)
            {
                temp_stop();
                state_ = GO_STRAIGHT;
                RCLCPP_WARN(
                    this->get_logger(),
                    "Turn timeout after %.2f seconds",
                    turn_elapsed_time
                );
                return;
            }

            //滞回阈值，防止命令反复切换：确保正前方安全、右侧安全
            if (front_min_distance < clear_distance_ || right_min_distance < side_clear_distance_)
            {
                turn_left();
            }
            else
            {
                obstacle_count_ = 0;
                move_forward();
                RCLCPP_INFO(
                    this->get_logger(),
                    "TURN_LIFT -> GO_STRAIGHT , Left: %.2f, Front: %.2f, Right: %.2f",
                    left_min_distance,
                    front_min_distance,
                    right_min_distance
                );
            }
        }
        else if(state_ == TURN_RIGHT)
        {

            //先判断是否超时，在判断是否继续运行
            double turn_elapsed_time = (this->now() - turn_start_time_).seconds();
            if (turn_elapsed_time > max_turn_time_)
            {
                temp_stop();
                state_ = GO_STRAIGHT;

                RCLCPP_WARN(
                    this->get_logger(),
                    "Turn timeout after %.2f seconds",
                    turn_elapsed_time
                );
                return;
            }

            if (front_min_distance < clear_distance_ || left_min_distance < side_clear_distance_)
            {
                turn_right();
            }
            else
            {
                obstacle_count_ = 0;
                move_forward();
                RCLCPP_INFO(
                    this->get_logger(),
                    "TURN_RIGHT -> GO_STRAIGHT , Left: %.2f, Front: %.2f, Right: %.2f",
                    left_min_distance,
                    front_min_distance,
                    right_min_distance
                );
            }
        }
    }

    double get_front_min_distance(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = msg->range_max;

        for(size_t i = 0; i < msg->ranges.size() ; i++) 
        {

            double angle = 
            msg->angle_min + 
            static_cast<double>(i) * msg->angle_increment;

            if( angle < -front_angle || angle > front_angle)
            {
                continue;
            }

            double distance = msg->ranges[i];

            if (!std::isfinite(distance))
            {
                consecutive_count = 0;
                continue;
            }
            

            if (distance < msg->range_min || distance > msg->range_max)
            {
                consecutive_count = 0;
                continue;
            }

            valid_count++;

            if(distance < min_distance)
            {
                min_distance = distance;
            }

            if (distance < stop_distance_)
            {
                consecutive_count++;

                if (consecutive_count >= 3)
                {
                    obstacle_detected = true;
                    break;
                }
            }
            else
            {
                consecutive_count = 0;
            }
        }       

        return min_distance;
    }

    //左右侧不需要加空间滤波
    double get_left_min_distance(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = msg->range_max;

        for(size_t i = 0; i < msg->ranges.size() ; i++)
        {
            double angle = 
            msg->angle_min + 
            static_cast<double>(i) * msg->angle_increment;

            if( angle < left_angle_min || angle > left_angle_max )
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

            valid_count++;

            if(distance < min_distance)
            {
                min_distance = distance;
            }
        }

        return min_distance;
    }

    double get_right_min_distance(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = msg->range_max;

        for(size_t i = 0; i < msg->ranges.size() ; i++)
        {

            double angle = 
            msg->angle_min + 
            static_cast<double>(i) * msg->angle_increment;

            if( angle < right_angle_min || angle > right_angle_max )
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

            valid_count++;

            if(distance < min_distance)
            {
                min_distance = distance;
            }
        }

        return min_distance;
    }

    void publish_cmd(double linear , double angular){

        geometry_msgs::msg::TwistStamped cmd;

        //说明：这条消息是什么时候发出来的。
        cmd.header.stamp = this->now();
        //说明：这条消息是基于哪个坐标系（这里是机器人自身坐标系“bas_link”）定义的。
        cmd.header.frame_id = "base_link";

        cmd.twist.linear.x = linear;
        cmd.twist.angular.z = angular;

        cmd_pub_->publish(cmd);

    }

    void turn_left(){
        publish_cmd(0.0 , turn_speed_);
        state_ = TURN_LEFT;
        //turn_start_time_ = this->now();
    }

    void turn_right(){
        publish_cmd(0.0 , -turn_speed_);
        state_ = TURN_RIGHT;
        //turn_start_time_ = this->now();
    }

    void move_forward(){
        publish_cmd(forward_speed_ , 0.0);
        state_ = GO_STRAIGHT;
    }

    void temp_stop(){
        publish_cmd(0.0 , 0.0);
    }

    
};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleAvoid>());
    rclcpp::shutdown();
    return 0;
}
