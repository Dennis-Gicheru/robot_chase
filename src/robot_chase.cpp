#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <cmath>

class RobotChase : public rclcpp::Node
{
public:
    RobotChase() : Node("robot_chase")
    {
        // 1. TF Buffer and Listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 2. Publisher for Rick's velocity
        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/rick/cmd_vel", 10);

        // 3. Timer for the control loop
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&RobotChase::timer_callback, this));
            
        RCLCPP_INFO(this->get_logger(), "Robot Chase Node has started! Rick is looking for Morty...");
    }
    

private:
    void timer_callback()
    {
        geometry_msgs::msg::TransformStamped t;

        
        try {
          
            // This gives us Morty's position (x,y) inside Rick's coordinate system.
            t = tf_buffer_->lookupTransform(
                "rick/base_link",  // Target Frame (Where we are)
                "morty/base_link", // Source Frame (Where we want to go)
                tf2::TimePointZero // Get the latest available transform
            );
        } catch (const tf2::TransformException & ex) {
           
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s", ex.what());
            return;
        }

     
        // CONTROL LOGIC
  

        // 1. Calculate Errors
        // x and y are Morty's coordinates relative to Rick.
        double error_x = t.transform.translation.x;
        double error_y = t.transform.translation.y;

        // Distance Error: Pythagorean theorem (hypotenuse)
        double error_distance = std::sqrt(pow(error_x, 2) + pow(error_y, 2));

        // Yaw Error: Angle to the target using atan2(y, x)
        double error_yaw = std::atan2(error_y, error_x);

        // 2. Define Gains (Kp)
        // kp_distance: Controls how fast he accelerates forward
        // kp_yaw: Controls how fast he turns
        double kp_distance = 0.5; 
        double kp_yaw = 1.0; 
        
        // Safety Threshold:
        if (error_distance < 0.35) { // 35cm stop distance
            error_distance = 0.0;
            error_yaw = 0.0;
        }

        // 3. Calculate Velocities
        geometry_msgs::msg::Twist msg;
        
        // Linear Velocity: Proportional to distance
       
        msg.linear.x = std::min(kp_distance * error_distance, 1.0); 

        // Angular Velocity: Proportional to angle error
        msg.angular.z = kp_yaw * error_yaw;

        // 4. Publish the Command
        publisher_->publish(msg);
        
        // RCLCPP_INFO(this->get_logger(), "Distance: %.2f, Angle: %.2f", error_distance, error_yaw);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotChase>());
    rclcpp::shutdown();
    return 0;
}