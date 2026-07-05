#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <tf2/utils.h>
#include <bvp_navigation/utils.hpp>
#include <bvp_navigation/potential_field_solver.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <chrono>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

class NavigationNode : public rclcpp::Node
{
    public:
        NavigationNode()
        : Node("navigation_BVP"), count_(0)
        {
            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
            timer_ = this->create_wall_timer(
                50ms, std::bind(&NavigationNode::cmd_vel_timer, this));

            goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_pose", 10, std::bind(&NavigationNode::goalCallback, this, std::placeholders::_1));

            map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( "map", 10,
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));
            
            odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>( "odom", 10,
            std::bind(&NavigationNode::odomCallback, this, std::placeholders::_1));
            
            potential_timer_ = this->create_wall_timer( /*To obtain the potential field*/
                            200ms, std::bind(&NavigationNode::updatePotential, this));

        }
    
    private:
        void cmd_vel_timer()
        {
            auto msg = geometry_msgs::msg::Twist();
            if(U.size() > 0){
                int px = std::floor((pose_[0] - originMap_[0])/resolution_);
                int py = std::floor((pose_[1] - originMap_[1])/resolution_);

                double grad_x = -(U(py,px+1) - U(py,px-1)) * 0.5;
                double grad_y = -(U(py+1,px) - U(py-1,px)) * 0.5;
                double theta_d = std::atan2(grad_y,grad_x);
                double theta_e = theta_d - pose_[2];
                double d = std::sqrt(std::pow(pose_[0] - goal_[0],2) + std::pow(pose_[1] - goal_[1],2));
                if(d > 1.1*resolution_){
                    msg.linear.x = Vmax_*std::tanh(kv*d)*std::exp(-std::pow(3 * theta_e, 4));
                    msg.angular.z = Wmax_*tanh(kw*theta_e);
                }else{
                    msg.linear.x = 0.0;
                    msg.angular.z = 0.0;
                }

                msg.linear.y = 0.0;
                msg.linear.z = 0.0;
                msg.angular.x = 0.0;
                msg.angular.y = 0.0;
                
                cmd_vel_pub_->publish(msg);
                /*RCLCPP_INFO(this->get_logger(),
                "Publishing: linear=[%.2f, %.2f, %.2f] angular=[%.2f, %.2f, %.2f]",
                msg.linear.x, msg.linear.y, msg.linear.z,
                msg.angular.x, msg.angular.y, msg.angular.z);*/
                }
            
        }

        void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {   
            goal_.clear();
            goal_.push_back(msg->pose.position.x);
            goal_.push_back(msg->pose.position.y);
            new_goal_ = true;
            RCLCPP_INFO(this->get_logger(), "Novo goal recebido: x=%.2f, y=%.2f",  goal_[0], goal_[1]);

        }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            int width = msg->info.width;
            int height = msg->info.height;
            resolution_ = msg->info.resolution;
            
            originMap_ =  std::vector<double>{msg->info.origin.position.x,
                                            msg->info.origin.position.y};

            RCLCPP_INFO(this->get_logger(), "Mapa recebido: %dx%d, resolucao=%.3f", width, height, resolution_);

            map_ = Eigen::MatrixXi::Ones(height, width);

            for (int i = 0; i < height; i++) {
                for (int j = 0; j < width; j++) {
                    int index = i * width + j;
                    if(msg->data[index] == 100){
                        map_(i, j) = 0;
                    }
                }
            }
            
            new_map_ = true;

        }

        void updatePotential(){
            if (map_.size() == 0 || goal_.empty()) {
                RCLCPP_WARN(this->get_logger(), "Aguardando mapa e/ou goal...");
                return;
            }
            int x = std::floor((goal_[0] - originMap_[0])/resolution_);
            int y = std::floor((goal_[1] - originMap_[1])/resolution_);
            Pdes.clear();
            Pdes.emplace_back(x, y);
            if(new_map_ || new_goal_){
                U = BVP(map_, Pdes, k_);
                new_map_ = false;
                new_goal_ = false;

            }else{
                return;
            }

        }

        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
                pose_ = std::vector<double>{msg->pose.pose.position.x, 
                                            msg->pose.pose.position.y, 
                                            tf2::getYaw(msg->pose.pose.orientation)};
        }

        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr potential_timer_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        size_t count_;  
        std::vector<double> goal_;
        std::vector<double> pose_;
        Eigen::MatrixXi map_;
        std::vector<double> originMap_;
        bool new_map_ = false;
        bool new_goal_ = false;
        Eigen::MatrixXd U;
        double k_ = 1.0;
        std::vector<std::pair<int,int>> Pdes;
        double resolution_;
        double Vmax_ = 0.3*0.8190;
        double Wmax_ = 0.8*4.7069;
        double kv = 2;
        double kw = 1.0;
        
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationNode>());
  rclcpp::shutdown();
  return 0;
}