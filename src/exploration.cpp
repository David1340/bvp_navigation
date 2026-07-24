#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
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
#include <limits>

using namespace std::chrono_literals;

class ExplorationNode : public rclcpp::Node
{
    public:
        ExplorationNode()
        : Node("exploration_BVP"), count_(0)
        {  
            Vmax_ = this->declare_parameter("linear_max_velocity", 0.2457);
            Wmax_ = this->declare_parameter("angular_max_velocity", 3.7655);
            k_ = this->declare_parameter("constant_k", 1.0);
            time_scan_expiration_ = this->declare_parameter("time_scan_expiration", 5.0);
            trust_range_ = this->declare_parameter("trust_range", 3.0);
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
                                            "trust_range = %.4f.\n"
                                            "theta = %.4f.\n"
                                            "ep = %.4f.\n"
                                            "solver_type = %s.\n"
                                            "gs_max_time_s = %.4f.\n"
                                            "gs_iter_chunk = %d.\n"
                                            "gs_tol = %.3e.\n",
                                            Vmax_, Wmax_, k_, time_scan_expiration_, trust_range_, theta_, ep_,
                                            solver_type_.c_str(), gs_max_time_s_, gs_iter_chunk_, gs_tol_);
            std::this_thread::sleep_for(std::chrono::seconds(3));

            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            cmd_vel_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            potential_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            scan_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10); 
            cmd_vel_timer_ = this->create_wall_timer(50ms, 
                                                    std::bind(&ExplorationNode::send_cmd_vel, this),
                                                    cmd_vel_callback_group_);

            map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( 
                "map", 10, std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));

            rclcpp::SubscriptionOptions scan_options;
            scan_options.callback_group = scan_callback_group_;
            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "scan", 10, std::bind(&ExplorationNode::scanCallback, this, std::placeholders::_1), scan_options);
            
            potential_timer_ = this->create_wall_timer( /*To obtain the potential field*/
                            200ms, std::bind(&ExplorationNode::updatePotential, this),
                            potential_callback_group_);

        }

    private:
        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
        {
            Eigen::MatrixXi map_scan_local;
            Eigen::MatrixXd last_seen_local;
            std::vector<double> origin_scan_local;
            std::string map_frame_local;
            double resolution_local = 0.0;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_SLAM_.size() == 0 || originMap_.empty() || resolution_ <= 0.0) {
                    return;
                }

                map_frame_local = map_frame_;
                resolution_local = resolution_;

                if (map_SCAN_.size() == 0) {
                    map_scan_local = Eigen::MatrixXi::Ones(map_SLAM_.rows(), map_SLAM_.cols());
                    last_seen_local = Eigen::MatrixXd::Zero(map_SLAM_.rows(), map_SLAM_.cols());
                    origin_scan_local = originMap_;
                } else {
                    map_scan_local = map_SCAN_;
                    last_seen_local = last_seen_SCAN_;
                    origin_scan_local = originScan_;
                }
            }

            geometry_msgs::msg::TransformStamped tf_msg;

            try {
                tf_msg = tf_buffer_->lookupTransform(
                    map_frame_local, msg->header.frame_id, tf2::TimePointZero);
            } catch (const tf2::TransformException & ex) {
                RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
                return;
            }

            tf2::Transform tf_scan_to_map;
            tf2::fromMsg(tf_msg.transform, tf_scan_to_map);

            double now = this->now().seconds();
            std::vector<std::pair<int, int>> obstacle_cells;
            obstacle_cells.reserve(msg->ranges.size());

            int min_x = std::numeric_limits<int>::max();
            int max_x = std::numeric_limits<int>::min();
            int min_y = std::numeric_limits<int>::max();
            int max_y = std::numeric_limits<int>::min();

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

                const int map_x = static_cast<int>(std::floor((p_map.x() - origin_scan_local[0]) / resolution_local));
                const int map_y = static_cast<int>(std::floor((p_map.y() - origin_scan_local[1]) / resolution_local));

                obstacle_cells.emplace_back(map_x, map_y);
                min_x = std::min(min_x, map_x);
                max_x = std::max(max_x, map_x);
                min_y = std::min(min_y, map_y);
                max_y = std::max(max_y, map_y);
            }

            if (obstacle_cells.empty()) {
                return;
            }

            const Eigen::Index pad_left = std::max<Eigen::Index>(0, -min_x);
            const Eigen::Index pad_right = std::max<Eigen::Index>(0, max_x - (map_scan_local.cols() - 1));
            const Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -min_y);
            const Eigen::Index pad_top = std::max<Eigen::Index>(0, max_y - (map_scan_local.rows() - 1));

            if (pad_left > 0 || pad_right > 0 || pad_bottom > 0 || pad_top > 0) {
                Eigen::MatrixXi map_aux = Eigen::MatrixXi::Ones(
                    map_scan_local.rows() + pad_top + pad_bottom,
                    map_scan_local.cols() + pad_left + pad_right
                );
                Eigen::MatrixXd last_seen_aux = Eigen::MatrixXd::Zero(
                    last_seen_local.rows() + pad_top + pad_bottom,
                    last_seen_local.cols() + pad_left + pad_right
                );

                map_aux.block(pad_top, pad_left, map_scan_local.rows(), map_scan_local.cols()) = map_scan_local;
                last_seen_aux.block(pad_top, pad_left, last_seen_local.rows(), last_seen_local.cols()) = last_seen_local;

                map_scan_local = std::move(map_aux);
                last_seen_local = std::move(last_seen_aux);
                origin_scan_local = std::vector<double>{
                    origin_scan_local[0] - pad_left * resolution_local,
                    origin_scan_local[1] - pad_bottom * resolution_local
                };
            }

            for (const auto & cell : obstacle_cells) {
                const int shifted_x = static_cast<int>(cell.first + pad_left);
                const int shifted_y = static_cast<int>(cell.second + pad_top);
                if (shifted_x >= 0 && shifted_x < map_scan_local.cols() && shifted_y >= 0 && shifted_y < map_scan_local.rows()) {
                    map_scan_local(shifted_y, shifted_x) = 0;
                    last_seen_local(shifted_y, shifted_x) = now;
                }
            }
            new_map_ = true;
            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_SCAN_ = std::move(map_scan_local);
                last_seen_SCAN_ = std::move(last_seen_local);
                originScan_ = std::move(origin_scan_local);
            }
        }
        
        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(map_mutex_);
            int width = msg->info.width;
            int height = msg->info.height;
            resolution_ = msg->info.resolution;
            
            originMap_ =  std::vector<double>{msg->info.origin.position.x,
                                            msg->info.origin.position.y};
            
            map_frame_ = msg->header.frame_id;

            map_SLAM_ = Eigen::MatrixXi::Ones(height, width);
            Pdes_.clear();
            for (int i = 0; i < height; i++) {
                for (int j = 0; j < width; j++) {
                    int index = i * width + j;
                    if(msg->data[index] == 100){
                        map_SLAM_(i, j) = 0;
                    }else if(msg->data[index] == -1){
                        Pdes_.emplace_back(j, i);
                    }
                }
            }
            new_map_ = true;
            if (map_SLAM_.rows() != old_map_.rows() ||
                map_SLAM_.cols() != old_map_.cols() ||
                !map_SLAM_.cwiseEqual(old_map_).all())
            {
                //new_map_ = true;
                old_map_ = map_SLAM_;
                RCLCPP_INFO(this->get_logger(), "Mapa atualizou %d x %d",height,width);
            }     

        }

        void updatePotential(){
            Eigen::MatrixXi map_slam_local;
            Eigen::MatrixXi map_scan_local;
            Eigen::MatrixXd last_seen_scan_local;
            std::vector<double> origin_map_local;
            std::vector<double> origin_scan_local;
            std::vector<std::pair<int,int>> pdes_local;
            Eigen::MatrixXd U_previous;
            double resolution_local = 0.0;
            bool should_recompute = false;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_SLAM_.size() == 0 ) {
                    RCLCPP_WARN(this->get_logger(), "Mapa está vazio: %s", map_SLAM_.size() == 0 ? "true" : "false");
                }

                should_recompute = (new_map_ || !U_converged_);
                if (!should_recompute) {
                    return;
                }

                map_slam_local = map_SLAM_;
                map_scan_local = map_SCAN_;
                last_seen_scan_local = last_seen_SCAN_;
                origin_map_local = originMap_;
                origin_scan_local = originScan_;
                pdes_local = Pdes_;
                U_previous = U;
                resolution_local = resolution_;
            }

            const double now = this->now().seconds();
            Eigen::MatrixXi map_bvp_local = map_slam_local;
            std::vector<double> origin_map_bpv_local = origin_map_local;

            for (int j = 0; j < map_scan_local.rows(); ++j) {
                for (int i = 0; i < map_scan_local.cols(); ++i) {
                    if (map_scan_local(j, i) == 0 &&
                        j < last_seen_scan_local.rows() && i < last_seen_scan_local.cols() &&
                        (now - last_seen_scan_local(j, i)) < time_scan_expiration_) {
                        const double j_scan = j * resolution_local + origin_scan_local[1];
                        const double i_scan = i * resolution_local + origin_scan_local[0];
                        const int j_bvp = static_cast<int>(std::floor((j_scan - origin_map_bpv_local[1]) / resolution_local));
                        const int i_bvp = static_cast<int>(std::floor((i_scan - origin_map_bpv_local[0]) / resolution_local));
                        if (j_bvp >= 0 && j_bvp < map_bvp_local.rows() && i_bvp >= 0 && i_bvp < map_bvp_local.cols()) {
                            map_bvp_local(j_bvp, i_bvp) = 0;
                        }
                    }
                }
            }

            Eigen::MatrixXd U_local;
            bool converged_local = true;

            if(solver_type_ == "One-shot"){
                U_local = BVP(map_bvp_local, pdes_local, k_, ep_, theta_);
                converged_local = true;
            }else if(solver_type_ == "Gauss-Seidel"){
                U_local = Eigen::MatrixXd::Zero(
                    map_bvp_local.rows(),
                    map_bvp_local.cols()
                );
                if (U_previous.size() > 0) {
                    const Eigen::Index copy_rows = std::min<Eigen::Index>(U_previous.rows(), map_bvp_local.rows());
                    const Eigen::Index copy_cols = std::min<Eigen::Index>(U_previous.cols(), map_bvp_local.cols());
                    U_local.block(0, 0, copy_rows, copy_cols) = U_previous.block(0, 0, copy_rows, copy_cols);
                }

                const auto start = std::chrono::steady_clock::now();
                double elapsed_s;
                converged_local = false;
                while (!converged_local) {
                    converged_local = BVP_GS(map_bvp_local, U_local, pdes_local, k_, ep_, theta_, gs_iter_chunk_, gs_tol_);
                    const auto now_tp = std::chrono::steady_clock::now();
                    elapsed_s = std::chrono::duration<double>(now_tp - start).count();
                    
                    if (elapsed_s >= gs_max_time_s_) {
                        break;
                    }
                }

                if (!converged_local) {
                    RCLCPP_INFO(this->get_logger(),
                        "Gauss-Seidel não convergiu no orçamento de tempo (%.4f s). Continuará no próximo ciclo.",
                        gs_max_time_s_);
                }else{
                    RCLCPP_INFO(this->get_logger(),
                        "Convergiu em (%f s)",elapsed_s);
                }

            }

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_BVP_ = std::move(map_bvp_local);
                originMap_BPV_ = std::move(origin_map_bpv_local);
                U = std::move(U_local);
                U_converged_ = converged_local;
                new_map_ = false;
                new_goal_ = false;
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

                Eigen::MatrixXd U_local;
                std::vector<std::pair<int,int>> pdes_local;
                std::vector<double> origin_map_bpv_local;
                double resolution_local = 0.0;
                {
                    std::lock_guard<std::mutex> lock(map_mutex_);
                    pose_ = std::vector<double>{x, y, yaw};
                    U_local = U;
                    pdes_local = Pdes_;
                    origin_map_bpv_local = originMap_BPV_;
                    resolution_local = resolution_;
                }

                if(U_local.size() > 0 && !pdes_local.empty() && origin_map_bpv_local.size() == 2 && resolution_local > 0.0){
                    auto msg_cmd_vel = geometry_msgs::msg::Twist();
                    double px = (pose_[0] - origin_map_bpv_local[0]) / resolution_local;
                    double py = (pose_[1] - origin_map_bpv_local[1]) / resolution_local;
                    std::vector<double> grad = bilinearGradient(U_local, px, py);

                    if(grad[0] == 0.0 && grad[1] == 0.0){
                        RCLCPP_WARN(this->get_logger(), "Gradiente nulo, não há pontos desconhecidos alcançáveis a partir da posição atual.");
                        {
                            std::lock_guard<std::mutex> lock(map_mutex_);
                            new_map_ = true;
                        }
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        return;
                    }

                    double theta_d = std::atan2(grad[1],grad[0]);
                    double theta_e = theta_d - pose_[2];
                    theta_e = tf2NormalizeAngle(theta_e);

                    msg_cmd_vel.linear.x = Vmax_*std::exp(-std::pow(3 * theta_e, 4));
                    msg_cmd_vel.angular.z = Wmax_*tanh(kw*theta_e);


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
        
    size_t count_;  
    //ROS2 parameters
    double k_;
    double ep_;
    double theta_;
    double Vmax_;
    double Wmax_;
    double time_scan_expiration_;
    double kv = 2;
    double kw = 1.0;
    //Publisher and subscribers
    rclcpp::TimerBase::SharedPtr cmd_vel_timer_;
    rclcpp::TimerBase::SharedPtr potential_timer_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::CallbackGroup::SharedPtr cmd_vel_callback_group_;
    rclcpp::CallbackGroup::SharedPtr potential_callback_group_;
    rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    //Map and scan data
    Eigen::MatrixXi map_SLAM_;
    Eigen::MatrixXi map_SCAN_;
    Eigen::MatrixXi map_BVP_;
    Eigen::MatrixXd last_seen_SCAN_;
    Eigen::MatrixXi old_map_;
    bool new_map_ = false;
    bool new_goal_ = false;
    std::vector<double> originMap_;
    std::vector<double> originScan_;
    std::vector<double> originMap_BPV_;
    std::vector<double> goal_;
    Eigen::MatrixXd U;
    std::mutex map_mutex_;
    double resolution_;
    std::string map_frame_;
    std::string solver_type_;
    double gs_max_time_s_;
    int gs_iter_chunk_;
    double gs_tol_;
    bool U_converged_ = true;
    double trust_range_;
    std::vector<std::pair<int,int>> Pdes_;
    std::vector<double> pose_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  rclcpp::shutdown();
  return 0;
}