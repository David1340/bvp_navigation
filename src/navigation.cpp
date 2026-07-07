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
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

class NavigationNode : public rclcpp::Node
{
    public:
        NavigationNode()
        : Node("navigation_BVP"), count_(0)
        {   
            Vmax_ = this->declare_parameter("linear_max_velocity", 0.2457);
            Wmax_ = this->declare_parameter("angular_max_velocity", 3.7655);
            k_ = this->declare_parameter("constant_k", 1.0);

            RCLCPP_INFO(this->get_logger(), "Parameters:\n"
                                            "linear_max_velocity = %.4f,\n"
                                            "angular_max_velocity = %.4f,\n" 
                                            "constant_k = %.4f.",  
                                            Vmax_, Wmax_, k_);
            std::this_thread::sleep_for(std::chrono::seconds(5));

            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10); 
            cmd_vel_timer_ = this->create_wall_timer(50ms, 
                                                    std::bind(&NavigationNode::send_cmd_vel, this));

            goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                            "goal_pose", 10, std::bind(&NavigationNode::goalCallback, this, std::placeholders::_1));

            map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( "map", 10,
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));
            
            potential_timer_ = this->create_wall_timer( /*To obtain the potential field*/
                            200ms, std::bind(&NavigationNode::updatePotential, this));
            
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        }
    
    private:

        void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {   
            goal_.clear();
            goal_.push_back(msg->pose.position.x);
            goal_.push_back(msg->pose.position.y);
            new_goal_ = true;
            RCLCPP_INFO(this->get_logger(), "New goal position: x=%.2f, y=%.2f",  goal_[0], goal_[1]);

        }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            int width = msg->info.width;
            int height = msg->info.height;
            resolution_ = msg->info.resolution;
            
            originMap_ =  std::vector<double>{msg->info.origin.position.x,
                                            msg->info.origin.position.y};

            map_ = Eigen::MatrixXi::Ones(height, width);

            for (int i = 0; i < height; i++) {
                for (int j = 0; j < width; j++) {
                    int index = i * width + j;
                    if(msg->data[index] == 100){
                        map_(i, j) = 0;
                    }
                }
            }
            
            if (map_.rows() != old_map_.rows() ||
                map_.cols() != old_map_.cols() ||
                !map_.cwiseEqual(old_map_).all())
            {
                new_map_ = true;
                old_map_ = map_;
                RCLCPP_INFO(this->get_logger(), "Mapa atualizou %d x %d",height,width);
            }     

        }

        void updatePotential(){
            if (map_.size() == 0 || goal_.empty()) {
                RCLCPP_WARN(this->get_logger(), "Aguardando mapa e/ou goal...");
                return;
            }
            int x = static_cast<int>(std::floor((goal_[0] - originMap_[0])/resolution_));
            int y = static_cast<int>(std::floor((goal_[1] - originMap_[1])/resolution_));
            Pdes.clear();
            Pdes.emplace_back(x, y);
            if(new_map_ || new_goal_){
                // Calcular expansao necessaria
                Eigen::Index pad_left   = std::max<Eigen::Index>(0, -Pdes[0].first);
                Eigen::Index pad_right  = std::max<Eigen::Index>(0, Pdes[0].first - (map_.cols() - 1));
                Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -Pdes[0].second);
                Eigen::Index pad_top    = std::max<Eigen::Index>(0, Pdes[0].second - (map_.rows() - 1));
                Eigen::MatrixXi map_expandido = Eigen::MatrixXi::Ones(
                    map_.rows() + pad_top + pad_bottom,
                    map_.cols() + pad_left + pad_right
                );

                map_expandido.block(pad_top, pad_left, map_.rows(),map_.cols()) = map_;
                map_ = std::move(map_expandido);
                originMap_local_ = std::vector<double>{originMap_[0] -pad_left*resolution_, originMap_[1] -pad_bottom*resolution_};
                x = static_cast<int>(std::floor((goal_[0] - originMap_local_[0])/resolution_));
                y = static_cast<int>(std::floor((goal_[1] - originMap_local_[1])/resolution_));
                Pdes.clear();
                Pdes.emplace_back(x, y);
                U = BVP(map_, Pdes, k_);
                new_map_ = false;
                new_goal_ = false;

            }else{
                return;
            }

        }

        void send_cmd_vel(){
            try {
                geometry_msgs::msg::TransformStamped tf;
                tf = tf_buffer_->lookupTransform(
                    "map",
                    "base_link",
                    tf2::TimePointZero);

                double x = tf.transform.translation.x;
                double y = tf.transform.translation.y;

                double yaw = tf2::getYaw(tf.transform.rotation);

                pose_ = std::vector<double>{x, y, yaw};

                if(U.size() > 0 && !goal_.empty()){
                    auto msg_cmd_vel = geometry_msgs::msg::Twist();
                    double px = (pose_[0] - originMap_local_[0])/resolution_;
                    double py = (pose_[1] - originMap_local_[1])/resolution_;
                    std::vector<double> grad = bilinearGradient(U,px,py);
                    
                    double theta_d = std::atan2(grad[1],grad[0]);
                    double theta_e = theta_d - pose_[2];
                    double d = std::sqrt(std::pow(pose_[0] - goal_[0],2) + std::pow(pose_[1] - goal_[1],2));
                    if(d > 1.1*resolution_){
                        msg_cmd_vel.linear.x = Vmax_*std::tanh(kv*d)*std::exp(-std::pow(3 * theta_e, 4));
                        msg_cmd_vel.angular.z = Wmax_*tanh(kw*theta_e);

                    }else{
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        RCLCPP_INFO(this->get_logger(), "Chegou ao destino x: %.3f, y: %.3f", pose_[0], pose_[1]);
                        goal_.clear();
                    }

                    msg_cmd_vel.linear.y = 0.0;
                    msg_cmd_vel.linear.z = 0.0;
                    msg_cmd_vel.angular.x = 0.0;
                    msg_cmd_vel.angular.y = 0.0;
                    
                    cmd_vel_pub_->publish(msg_cmd_vel);
                }

            }
            catch (tf2::TransformException &ex) {
                RCLCPP_WARN(this->get_logger(), "%s", ex.what());
            }

        }

        rclcpp::TimerBase::SharedPtr cmd_vel_timer_;
        rclcpp::TimerBase::SharedPtr potential_timer_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        size_t count_;  
        std::vector<double> goal_;
        std::vector<double> pose_;
        Eigen::MatrixXi map_;
        Eigen::MatrixXi old_map_;
        std::vector<double> originMap_;
        std::vector<double> originMap_local_;
        bool new_map_ = false;
        bool new_goal_ = false;
        Eigen::MatrixXd U;
        double k_;
        std::vector<std::pair<int,int>> Pdes;
        double resolution_;
        double kv = 2;
        double kw = 1.0;
        double Vmax_;
        double Wmax_;
        
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationNode>());
  rclcpp::shutdown();
  return 0;
}