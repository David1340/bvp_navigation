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
#include <sensor_msgs/msg/laser_scan.hpp>
#include <chrono>
#include <cmath>
#include <mutex>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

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
            time_scan_expiration_ = this->declare_parameter("time_scan_expiration", 5.0);
            theta_ = this->declare_parameter("theta", 0.0);
            ep_ = this->declare_parameter("ep", 0.0);
            solver_type_ = this->declare_parameter("solver_type", "One-shot");
            gs_max_time_s_ = this->declare_parameter("gs_max_time_s", 0.18);
            gs_iter_chunk_ = this->declare_parameter("gs_iter_chunk", 200);
            gs_tol_ = this->declare_parameter("gs_tol", 1e-30);
            if(gs_max_time_s_ > 0.18){
                gs_max_time_s_ = 0.18;
                RCLCPP_WARN(this->get_logger(), "gs_max_time_s is too high, setting to 0.18");

            }
            RCLCPP_INFO(this->get_logger(), "Parameters:\n"
                                            "linear_max_velocity = %.4f,\n"
                                            "angular_max_velocity = %.4f,\n" 
                                            "constant_k = %.4f.\n" 
                                            "time_scan_expiration = %.4f.\n"
                                            "theta = %.4f.\n"
                                            "ep = %.4f.\n"
                                            "solver_type = %s.\n"
                                            "gs_max_time_s = %.4f.\n"
                                            "gs_iter_chunk = %d.\n"
                                            "gs_tol = %.3e.\n",
                                            Vmax_, Wmax_, k_, time_scan_expiration_, theta_, ep_,
                                            solver_type_.c_str(), gs_max_time_s_, gs_iter_chunk_, gs_tol_);
            std::this_thread::sleep_for(std::chrono::seconds(3));

            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10); 
            cmd_vel_timer_ = this->create_wall_timer(50ms, 
                                                    std::bind(&NavigationNode::send_cmd_vel, this));

            goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                            "goal_pose", 10, std::bind(&NavigationNode::goalCallback, this, std::placeholders::_1));

            map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( 
                "map", 10, std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "scan", 10, std::bind(&NavigationNode::scanCallback, this, std::placeholders::_1));
            
            potential_timer_ = this->create_wall_timer( /*To obtain the potential field*/
                            200ms, std::bind(&NavigationNode::updatePotential, this));
            


        }
    
    private:

        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
        {
            if (map_SLAM_.size() == 0 || originMap_.empty()) {
                return;
            }

            geometry_msgs::msg::TransformStamped tf_msg;

            try {
                tf_msg = tf_buffer_->lookupTransform(
                    map_frame_, msg->header.frame_id, tf2::TimePointZero);
            } catch (const tf2::TransformException & ex) {
                RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
                return;
            }

            tf2::Transform tf_scan_to_map;
            tf2::fromMsg(tf_msg.transform, tf_scan_to_map);
            
            std::lock_guard<std::mutex> lock(map_mutex_);

            double now = this->now().seconds();
            if(map_SCAN_.size() == 0){
                map_SCAN_ = Eigen::MatrixXi::Ones(map_SLAM_.rows(), map_SLAM_.cols());
                originScan_ = originMap_;
                last_seen_SCAN_ = Eigen::MatrixXi::Zero(map_SLAM_.rows(), map_SLAM_.cols());
            }
            for (size_t k = 0; k < msg->ranges.size(); ++k) {
                const double r = msg->ranges[k];
                if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
                    continue;
                }
                if (r > trust_range_) {
                    continue;
                }

                const double angle = msg->angle_min + static_cast<double>(k) * msg->angle_increment;
                const double scan_x = r * std::cos(angle);
                const double scan_y = r * std::sin(angle);

                // point in the laser frame
                tf2::Vector3 p_scan(scan_x, scan_y, 0.0);

                // point transformed into the map frame
                tf2::Vector3 p_map = tf_scan_to_map * p_scan;

                const int map_x = static_cast<int>(std::floor((p_map.x() - originScan_[0]) / resolution_));
                const int map_y = static_cast<int>(std::floor((p_map.y() - originScan_[1]) / resolution_));
                
                // Calcular expansao necessaria
                Eigen::Index pad_left   = std::max<Eigen::Index>(0, -map_x);
                Eigen::Index pad_right  = std::max<Eigen::Index>(0, map_x - (map_SCAN_.cols() - 1));
                Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -map_y);
                Eigen::Index pad_top    = std::max<Eigen::Index>(0, map_y - (map_SCAN_.rows() - 1));
                Eigen::MatrixXi map_aux = Eigen::MatrixXi::Ones(
                    map_SCAN_.rows() + pad_top + pad_bottom,
                    map_SCAN_.cols() + pad_left + pad_right
                );
                Eigen::MatrixXi last_seen_aux = Eigen::MatrixXi::Zero(
                    last_seen_SCAN_.rows() + pad_top + pad_bottom,
                    last_seen_SCAN_.cols() + pad_left + pad_right
                );

                map_aux.block(pad_top, pad_left, map_SCAN_.rows(), map_SCAN_.cols()) = map_SCAN_;
                last_seen_aux.block(pad_top, pad_left, last_seen_SCAN_.rows(), last_seen_SCAN_.cols()) = last_seen_SCAN_;
    
                originScan_ = std::vector<double>{originScan_[0] - pad_left * resolution_, originScan_[1] - pad_bottom * resolution_};

                if (map_x >= 0 && map_x < map_aux.cols() && map_y >= 0 && map_y < map_aux.rows()) {
                    map_aux(map_y, map_x) = 0; // Mark as obstacle
                    last_seen_aux(map_y, map_x) = now; 
                }
                map_SCAN_ = map_aux;
                last_seen_SCAN_ = last_seen_aux;

            }
        }

        void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {   
            goal_.clear();
            U = Eigen::MatrixXd();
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
            
            map_frame_ = msg->header.frame_id;

            map_SLAM_ = Eigen::MatrixXi::Ones(height, width);

            for (int i = 0; i < height; i++) {
                for (int j = 0; j < width; j++) {
                    int index = i * width + j;
                    if(msg->data[index] == 100){
                        map_SLAM_(i, j) = 0;
                    }
                }
            }
            
            if (map_SLAM_.rows() != old_map_.rows() ||
                map_SLAM_.cols() != old_map_.cols() ||
                !map_SLAM_.cwiseEqual(old_map_).all())
            {
                new_map_ = true;
                old_map_ = map_SLAM_;
                RCLCPP_INFO(this->get_logger(), "Mapa atualizou %d x %d",height,width);
            }     

        }

        void updatePotential(){
            if (map_SLAM_.size() == 0 || goal_.empty() || map_SCAN_.size() == 0 || last_seen_SCAN_.size() == 0) {
                RCLCPP_WARN(this->get_logger(), "Mapa está vazio: %s", map_SLAM_.size() == 0 ? "true" : "false");
                RCLCPP_WARN(this->get_logger(), "Não há destinos selecionados: %s", goal_.empty() ? "true" : "false");
                RCLCPP_WARN(this->get_logger(), "Não há scan disponível: %s", map_SCAN_.size() == 0 ? "true" : "false");
                return;
            }
            int x = static_cast<int>(std::floor((goal_[0] - originMap_[0])/resolution_));
            int y = static_cast<int>(std::floor((goal_[1] - originMap_[1])/resolution_));
            Pdes.clear();
            Pdes.emplace_back(x, y);
            const double now = this->now().seconds();
            if(new_map_ || new_goal_ || !U_converged_){
                // Calcular expansao necessaria
                Eigen::Index pad_left   = std::max<Eigen::Index>(0, -Pdes[0].first);
                Eigen::Index pad_right  = std::max<Eigen::Index>(0, Pdes[0].first - (map_SLAM_.cols() - 1));
                Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -Pdes[0].second);
                Eigen::Index pad_top    = std::max<Eigen::Index>(0, Pdes[0].second - (map_SLAM_.rows() - 1));

                map_BVP_ = Eigen::MatrixXi::Ones(
                    map_SLAM_.rows() + pad_top + pad_bottom,
                    map_SLAM_.cols() + pad_left + pad_right
                );

                map_BVP_.block(pad_top, pad_left, map_SLAM_.rows(),map_SLAM_.cols()) = map_SLAM_;

                originMap_BPV_ = std::vector<double>{originMap_[0] -pad_left*resolution_, originMap_[1] -pad_bottom*resolution_};
                x = static_cast<int>(std::floor((goal_[0] - originMap_BPV_[0])/resolution_));
                y = static_cast<int>(std::floor((goal_[1] - originMap_BPV_[1])/resolution_));
                Pdes.clear();
                Pdes.emplace_back(x, y);

                for (int j = 0; j < map_SCAN_.rows(); ++j) {
                    for (int i = 0; i < map_SCAN_.cols(); ++i) {
                        if (map_SCAN_(j, i) == 0 &&
                            j < last_seen_SCAN_.rows() && i < last_seen_SCAN_.cols() &&
                            (now - last_seen_SCAN_(j, i)) < time_scan_expiration_ ) 
                            {
                            double j_SCAN = j * resolution_ + originScan_[1];
                            double i_SCAN = i * resolution_ + originScan_[0];
                            int j_BVP = static_cast<int>(std::floor((j_SCAN - originMap_BPV_[1]) / resolution_));
                            int i_BVP = static_cast<int>(std::floor((i_SCAN - originMap_BPV_[0]) / resolution_));
                            if (j_BVP >= 0 && j_BVP < map_BVP_.rows() && i_BVP >= 0 && i_BVP < map_BVP_.cols()) {
                                map_BVP_(j_BVP, i_BVP) = 0;
                            }
                        }
                    }
                }
                
                if(solver_type_ == "One-shot"){
                    U = BVP(map_BVP_, Pdes, k_, ep_, theta_);
                    U_converged_ = true;
                }else if(solver_type_ == "Gauss-Seidel"){
                    Eigen::MatrixXd U_aux = Eigen::MatrixXd::Zero(
                        map_BVP_.rows(),
                        map_BVP_.cols()
                    );
                    if (U.size() > 0) {
                        const Eigen::Index copy_rows = std::min<Eigen::Index>(U.rows(), map_BVP_.rows() - pad_top);
                        const Eigen::Index copy_cols = std::min<Eigen::Index>(U.cols(), map_BVP_.cols() - pad_left);
                        U_aux.block(pad_top, pad_left, copy_rows, copy_cols) = U.block(0, 0, copy_rows, copy_cols);
                    }
                    U = U_aux;

                    const auto start = std::chrono::steady_clock::now();
                    U_converged_ = false;
                    while (!U_converged_) {
                        U_converged_ = BVP_GS(map_BVP_, U, Pdes, k_, ep_, theta_, gs_iter_chunk_, gs_tol_);
                        const auto now_tp = std::chrono::steady_clock::now();
                        const double elapsed_s = std::chrono::duration<double>(now_tp - start).count();
                        if (elapsed_s >= gs_max_time_s_) {
                            break;
                        }
                    }

                    if (!U_converged_) {
                        RCLCPP_DEBUG(this->get_logger(),
                            "Gauss-Seidel não convergiu no orçamento de tempo (%.4f s). Continuará no próximo ciclo.",
                            gs_max_time_s_);
                    }
                }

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
                    double px = (pose_[0] - originMap_BPV_[0])/resolution_;
                    double py = (pose_[1] - originMap_BPV_[1])/resolution_;
                    std::vector<double> grad = bilinearGradient(U,px,py);
                    if(grad[0] == 0.0 && grad[1] == 0.0){
                        new_map_ = true;
                        RCLCPP_WARN(this->get_logger(), "Gradiente nulo, o destino não é alcançável a partir da posição atual.");
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        return;
                    }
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
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::mutex map_mutex_;
        size_t count_;  
        std::vector<double> goal_;
        std::vector<double> pose_;
        Eigen::MatrixXi map_SLAM_;
        Eigen::MatrixXi old_map_;
        Eigen::MatrixXi map_BVP_;
        Eigen::MatrixXi map_SCAN_;
        Eigen::MatrixXi last_seen_SCAN_;
        double time_scan_expiration_; // Tempo em segundos para considerar um ponto do scan como válido
        std::vector<double> originMap_;
        std::vector<double> originMap_BPV_;
        std::vector<double> originScan_;
        bool new_map_ = false;
        bool new_goal_ = false;
        Eigen::MatrixXd U;
        //Parametro do BPV
        double k_;
        double ep_;
        double theta_;
        std::vector<std::pair<int,int>> Pdes;
        double resolution_;
        double kv = 2;
        double kw = 1.0;
        double Vmax_;
        double Wmax_;
        double trust_range_ = 100.0;
        std::string map_frame_;
        std::string solver_type_;
        double gs_max_time_s_;
        int gs_iter_chunk_;
        double gs_tol_;
        bool U_converged_ = true;
        
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationNode>());
  rclcpp::shutdown();
  return 0;
}