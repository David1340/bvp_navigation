#include <Eigen/Dense>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include <tf2/utils.h>
#include <bvp_navigation/grid_utils.hpp>
#include <bvp_navigation/utils.hpp>
#include <bvp_navigation/potential_field_solver.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <chrono>
#include <stdexcept>
#include <cmath>
#include <mutex>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>

using namespace std::chrono_literals;

// Minimum interval between repetitions of periodic log messages
constexpr int kLogThrottleMs = 5000;

class NavigationNode : public rclcpp::Node
{
    public:
        NavigationNode()
        : Node("navigation_BVP")
        {   
            Vmax_ = this->declare_parameter("linear_max_velocity", 0.2457);
            Wmax_ = this->declare_parameter("angular_max_velocity", 3.7655);
            k_ = this->declare_parameter("constant_k", 1.0);
            time_scan_expiration_ = this->declare_parameter("time_scan_expiration", 1.0);
            trust_range_ = this->declare_parameter("trust_range", 0.6);
            theta_ = this->declare_parameter("theta", 0.0);
            ep_ = this->declare_parameter("ep", 0.0);
            threshold_gradient = this->declare_parameter("threshold_gradient", 0.0);
            solver_type_ = this->declare_parameter("solver_type", "Gauss-Seidel");
            publish_mapa_bvp_ = this->declare_parameter("publish_mapa_bvp", true);
            working_grid_resolution_ = this->declare_parameter("working_grid_resolution", 0.2);
            gs_max_time_s_ = this->declare_parameter("gs_max_time_s", 0.18);
            gs_iter_chunk_ = this->declare_parameter("gs_iter_chunk", 50);
            gs_tol_ = this->declare_parameter("gs_tol", 0.0);
            reachable_check_period_s_ = this->declare_parameter("reachable_check_period_s", 1.0);
            if (working_grid_resolution_ <= 0.0) {
                RCLCPP_WARN(this->get_logger(), "working_grid_resolution <= 0.0. Using map native resolution.");
            }
            // Stop the node on invalid solver parameters
            const std::string param_error = checkSolverParameters(solver_type_, k_, ep_);
            if (!param_error.empty()) {
                RCLCPP_FATAL(this->get_logger(), "Parâmetros inválidos: %s", param_error.c_str());
                throw std::invalid_argument(param_error);
            }
            if (reachable_check_period_s_ <= 0.0) {
                reachable_check_period_s_ = 1.0;
                RCLCPP_WARN(this->get_logger(), "reachable_check_period_s <= 0.0, setting to 1.0s");
            }
            constexpr double kCmdVelPeriodS = 0.05;
            reachable_check_every_n_calls_ = std::max<int>(
                1, static_cast<int>(std::lround(reachable_check_period_s_ / kCmdVelPeriodS)));
            reachable_check_counter_ = reachable_check_every_n_calls_;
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
                                            "working_grid_resolution = %.4f.\n"
                                            "theta = %.4f.\n"
                                            "ep = %.4f.\n"
                                            "solver_type = %s.\n"
                                            "publish_mapa_bvp = %s.\n"
                                            "gs_max_time_s = %.4f.\n"
                                            "gs_iter_chunk = %d.\n"
                                            "gs_tol = %.3e.\n"
                                            "reachable_check_period_s = %.3f (a cada %d callbacks).\n",
                                            Vmax_, Wmax_, k_, time_scan_expiration_, trust_range_, working_grid_resolution_, theta_, ep_,
                                            solver_type_.c_str(), publish_mapa_bvp_ ? "true" : "false", gs_max_time_s_, gs_iter_chunk_, gs_tol_,
                                            reachable_check_period_s_, reachable_check_every_n_calls_);
            std::this_thread::sleep_for(std::chrono::seconds(3));

            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            cmd_vel_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            potential_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            scan_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1); 
            mapa_bvp_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
                "mapa_bvp", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
            cmd_vel_timer_ = this->create_wall_timer(50ms, 
                                                    std::bind(&NavigationNode::send_cmd_vel, this),
                                                    cmd_vel_callback_group_);

            goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                            "goal_pose", 10, std::bind(&NavigationNode::goalCallback, this, std::placeholders::_1));

            map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>( 
                "map", 10, std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

            rclcpp::SubscriptionOptions scan_options;
            scan_options.callback_group = scan_callback_group_;
            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "scan", 10, std::bind(&NavigationNode::scanCallback, this, std::placeholders::_1), scan_options);
            
            potential_timer_ = this->create_wall_timer( /*To obtain the potential field*/
                            200ms, std::bind(&NavigationNode::updatePotential, this),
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
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs, "TF lookup failed: %s", ex.what());
                return;
            }

            tf2::Transform tf_scan_to_map;
            tf2::fromMsg(tf_msg.transform, tf_scan_to_map);

            if (!addScanToGrid(*msg, tf_scan_to_map, resolution_local, trust_range_, this->now().seconds(),
                               map_scan_local, last_seen_local, origin_scan_local)) {
                return;
            }

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_SCAN_ = std::move(map_scan_local);
                last_seen_SCAN_ = std::move(last_seen_local);
                originScan_ = std::move(origin_scan_local);
            }
        }

        void publishBvpMap()
        {
            Eigen::MatrixXi map_bvp_local;
            std::vector<double> origin_bvp_local;
            std::string map_frame_local;
            double resolution_local = 0.0;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_BVP_.size() == 0 || originMap_BPV_.size() != 2 || resolution_ <= 0.0 || map_frame_.empty()) {
                    return;
                }

                map_bvp_local = map_BVP_;
                origin_bvp_local = originMap_BPV_;
                map_frame_local = map_frame_;
                resolution_local = resolution_;
            }

            mapa_bvp_pub_->publish(toOccupancyGrid(
                map_bvp_local, origin_bvp_local, resolution_local, map_frame_local, this->now()));
        }

        void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {   
            std::lock_guard<std::mutex> lock(map_mutex_);
            goal_.clear();
            U = Eigen::MatrixXd();
            goal_.push_back(msg->pose.position.x);
            goal_.push_back(msg->pose.position.y);
            gradient_null_warned_ = false;
            RCLCPP_INFO(this->get_logger(), "New goal position: x=%.2f, y=%.2f",  goal_[0], goal_[1]);

        }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            const WorkingGridResult converted = buildWorkingGrid(*msg, working_grid_resolution_, false);
            if (converted.map.size() == 0) {
                return;
            }

            std::lock_guard<std::mutex> lock(map_mutex_);
            const int width = static_cast<int>(converted.map.cols());
            const int height = static_cast<int>(converted.map.rows());
            resolution_ = converted.resolution;

            originMap_ = converted.origin;
            
            map_frame_ = msg->header.frame_id;

            map_SLAM_ = converted.map;
            
            if (map_SLAM_.rows() != old_map_.rows() ||
                map_SLAM_.cols() != old_map_.cols() ||
                !map_SLAM_.cwiseEqual(old_map_).all())
            {
                old_map_ = map_SLAM_;
                RCLCPP_DEBUG(this->get_logger(),
                             "Mapa atualizou %d x %d (origem %.3f, %.3f, res %.3f)",
                             width, height, originMap_[0], originMap_[1], resolution_);
            }     

        }

        void updatePotential(){
            Eigen::MatrixXi map_slam_local;
            Eigen::MatrixXi map_scan_local;
            Eigen::MatrixXd last_seen_scan_local;
            std::vector<double> goal_local;
            std::vector<double> origin_map_local;
            std::vector<double> origin_scan_local;
            Eigen::MatrixXd U_previous;
            std::vector<double> origin_previous;  // origin of the grid of U_previous
            double resolution_local = 0.0;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_SLAM_.size() == 0) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs, "Mapa está vazio: aguardando o primeiro mapa.");
                    return;
                }
                if (goal_.empty()) {
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs,
                                         "Aguardando objetivo em goal_pose.");
                    return;
                }

                map_slam_local = map_SLAM_;
                map_scan_local = map_SCAN_;
                last_seen_scan_local = last_seen_SCAN_;
                goal_local = goal_;
                origin_map_local = originMap_;
                origin_scan_local = originScan_;
                U_previous = U;
                origin_previous = originMap_BPV_;
                resolution_local = resolution_;
            }

            int x = static_cast<int>(std::floor((goal_local[0] - origin_map_local[0]) / resolution_local));
            int y = static_cast<int>(std::floor((goal_local[1] - origin_map_local[1]) / resolution_local));
            std::vector<std::pair<int, int>> pdes_local;
            pdes_local.emplace_back(x, y);

            Eigen::Index pad_left = std::max<Eigen::Index>(0, -pdes_local[0].first);
            Eigen::Index pad_right = std::max<Eigen::Index>(0, pdes_local[0].first - (map_slam_local.cols() - 1));
            Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -pdes_local[0].second);
            Eigen::Index pad_top = std::max<Eigen::Index>(0, pdes_local[0].second - (map_slam_local.rows() - 1));

            Eigen::MatrixXi map_bvp_local = Eigen::MatrixXi::Ones(
                map_slam_local.rows() + pad_top + pad_bottom,
                map_slam_local.cols() + pad_left + pad_right
            );

            map_bvp_local.block(pad_bottom, pad_left, map_slam_local.rows(), map_slam_local.cols()) = map_slam_local;

            std::vector<double> origin_map_bpv_local{
                origin_map_local[0] - pad_left * resolution_local,
                origin_map_local[1] - pad_bottom * resolution_local
            };

            x = static_cast<int>(std::floor((goal_local[0] - origin_map_bpv_local[0]) / resolution_local));
            y = static_cast<int>(std::floor((goal_local[1] - origin_map_bpv_local[1]) / resolution_local));
            pdes_local.clear();
            pdes_local.emplace_back(x, y);

            const double now = this->now().seconds();
            for (int j = 0; j < map_scan_local.rows(); ++j) {
                for (int i = 0; i < map_scan_local.cols(); ++i) {
                    if (map_scan_local(j, i) == 0 &&
                        j < last_seen_scan_local.rows() && i < last_seen_scan_local.cols() &&
                        (now - last_seen_scan_local(j, i)) < time_scan_expiration_) {
                        const double j_scan = j * resolution_local + origin_scan_local[1];
                        const double i_scan = i * resolution_local + origin_scan_local[0];
                        // round: BVP cell that contains the center of the scan cell (the grids may be
                        // misaligned by a fraction of a cell)
                        const int j_bvp = static_cast<int>(std::round((j_scan - origin_map_bpv_local[1]) / resolution_local));
                        const int i_bvp = static_cast<int>(std::round((i_scan - origin_map_bpv_local[0]) / resolution_local));
                        if (j_bvp >= 0 && j_bvp < map_bvp_local.rows() && i_bvp >= 0 && i_bvp < map_bvp_local.cols()) {
                            map_bvp_local(j_bvp, i_bvp) = 0;
                        }
                    }
                }
            }

            // One-shot: skip the solve if grid, origin and goal cell are the same as in the
            // last solve, since the field would be identical
            if (solver_type_ == "One-shot") {
                std::lock_guard<std::mutex> lock(map_mutex_);
                const bool same_problem = U.size() > 0 &&
                    map_BVP_.rows() == map_bvp_local.rows() && map_BVP_.cols() == map_bvp_local.cols() &&
                    map_BVP_.cwiseEqual(map_bvp_local).all() &&
                    originMap_BPV_ == origin_map_bpv_local &&
                    pdes_BVP_ == pdes_local;
                if (same_problem) {
                    return;
                }
            }

            Eigen::MatrixXd U_local;

            if (solver_type_ == "One-shot") {
                U_local = BVP(map_bvp_local, pdes_local, k_, ep_, theta_);
                RCLCPP_DEBUG(this->get_logger(), "Campo atualizado (One-shot)");
            } else if (solver_type_ == "Gauss-Seidel") {
                // Warm start: put the previous field at the same world position on the new grid
                if (U_previous.size() > 0 && origin_previous.size() == 2) {
                    U_previous = alignField(U_previous, origin_previous, origin_map_bpv_local, resolution_local,
                                            map_bvp_local.rows(), map_bvp_local.cols());
                }
                U_local = std::move(U_previous);
                const bool converged_local = BVP_GS_timed(map_bvp_local, U_local, pdes_local, k_, ep_, theta_,
                                                          gs_iter_chunk_, gs_tol_, gs_max_time_s_);

                if (!converged_local) {
                    RCLCPP_DEBUG(this->get_logger(),
                        "Gauss-Seidel não convergiu no orçamento de tempo (%.4f s). Continuará no próximo ciclo.",
                        gs_max_time_s_);
                }
            }

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (goal_ != goal_local) {
                    return;  // goal changed while solving: this field is for the old goal
                }
                map_BVP_ = std::move(map_bvp_local);
                originMap_BPV_ = std::move(origin_map_bpv_local);
                pdes_BVP_ = pdes_local;
                U = std::move(U_local);
            }

            if (publish_mapa_bvp_) {
                publishBvpMap();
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
                Eigen::MatrixXi map_bvp_local;
                std::vector<std::pair<int,int>> pdes_local;
                std::vector<double> goal_local;
                std::vector<double> origin_map_bpv_local;
                double resolution_local = 0.0;
                {
                    std::lock_guard<std::mutex> lock(map_mutex_);
                    pose_ = std::vector<double>{x, y, yaw};
                    U_local = U;
                    map_bvp_local = map_BVP_;
                    pdes_local = pdes_BVP_;
                    goal_local = goal_;
                    origin_map_bpv_local = originMap_BPV_;
                    resolution_local = resolution_;
                }

                if(U_local.size() > 0 && !goal_local.empty() && origin_map_bpv_local.size() == 2 && resolution_local > 0.0){
                    auto msg_cmd_vel = geometry_msgs::msg::Twist();
                    double px = worldToGridIndex(pose_[0], origin_map_bpv_local[0], resolution_local);
                    double py = worldToGridIndex(pose_[1], origin_map_bpv_local[1], resolution_local);
                    std::vector<double> grad = bilinearGradient(U_local, px, py);
                    double norm = std::hypot(grad[0], grad[1]);

                    // Same pattern as exploration: check every reachable_check_period_s, and at once
                    // when the goal cell changes
                    if (reachable_check_counter_ >= reachable_check_every_n_calls_ || pdes_local != last_checked_pdes_) {
                        last_has_reachable_destination_ =
                            hasReachableDestinationFromPose(map_bvp_local, pdes_local, px, py, false);
                        last_checked_pdes_ = pdes_local;
                        reachable_check_counter_ = 0;
                    }
                    reachable_check_counter_++;
                    if (!last_has_reachable_destination_) {
                        // The goal may become reachable when the map changes: stop and keep the goal
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs,
                                             "Destino inalcançável a partir da posição atual: aguardando mudança no mapa.");
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        return;
                    }

                    if(norm <= threshold_gradient){  // <=: with threshold 0, an exactly null gradient stops the robot
                        bool should_warn = false;
                        {
                            std::lock_guard<std::mutex> lock(map_mutex_);
                            if (!gradient_null_warned_) {
                                gradient_null_warned_ = true;
                                should_warn = true;
                            }
                        }
                        if (should_warn) {
                            RCLCPP_WARN(this->get_logger(), "Gradiente nulo (%.1e <= %.1e), o destino não é alcançável a partir da posição atual.", norm, threshold_gradient);
                        }
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        return;
                    } else {
                        std::lock_guard<std::mutex> lock(map_mutex_);
                        gradient_null_warned_ = false;
                    }
                    double theta_d = std::atan2(grad[1],grad[0]);
                    double theta_e = theta_d - pose_[2];
                    theta_e = tf2NormalizeAngle(theta_e);
                    double d = std::sqrt(std::pow(pose_[0] - goal_local[0],2) + std::pow(pose_[1] - goal_local[1],2));
                    if(d > 1.5 * resolution_local){
                        msg_cmd_vel.linear.x = Vmax_*std::tanh(kv*d)*std::exp(-std::pow(3 * theta_e, 4));
                        msg_cmd_vel.angular.z = Wmax_*tanh(kw*theta_e);

                    }else{
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        RCLCPP_INFO(this->get_logger(), "Chegou ao destino x: %.3f, y: %.3f", pose_[0], pose_[1]);
                        std::lock_guard<std::mutex> lock(map_mutex_);
                        goal_.clear();
                        gradient_null_warned_ = false;
                    }

                    msg_cmd_vel.linear.y = 0.0;
                    msg_cmd_vel.linear.z = 0.0;
                    msg_cmd_vel.angular.x = 0.0;
                    msg_cmd_vel.angular.y = 0.0;
                    
                    cmd_vel_pub_->publish(msg_cmd_vel);
                }

            }
            catch (tf2::TransformException &ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs, "%s", ex.what());
            }

        }

        rclcpp::TimerBase::SharedPtr cmd_vel_timer_;
        rclcpp::TimerBase::SharedPtr potential_timer_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
        rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr mapa_bvp_pub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
        rclcpp::CallbackGroup::SharedPtr cmd_vel_callback_group_;
        rclcpp::CallbackGroup::SharedPtr potential_callback_group_;
        rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::mutex map_mutex_;
        std::vector<double> goal_;
        std::vector<double> pose_;
        Eigen::MatrixXi map_SLAM_;
        Eigen::MatrixXi old_map_;
        Eigen::MatrixXi map_BVP_;
        Eigen::MatrixXi map_SCAN_;
        Eigen::MatrixXd last_seen_SCAN_;
        double time_scan_expiration_; // Tempo em segundos para considerar um ponto do scan como válido
        std::vector<double> originMap_;
        std::vector<double> originMap_BPV_;
        std::vector<std::pair<int,int>> pdes_BVP_;  // goal cell of the current field U
        std::vector<double> originScan_;
        Eigen::MatrixXd U;
        //Parametro do BPV
        double k_;
        double ep_;
        double theta_;
        double resolution_;
        double kv = 2;
        double kw = 1.0;
        double Vmax_;
        double Wmax_;
        double trust_range_;
        std::string map_frame_;
        std::string solver_type_;
        double gs_max_time_s_;
        int gs_iter_chunk_;
        double gs_tol_;
        double threshold_gradient;
        bool gradient_null_warned_ = false;
        // Reachability check (send_cmd_vel thread only)
        double reachable_check_period_s_;
        int reachable_check_every_n_calls_ = 20;
        int reachable_check_counter_ = 20;
        bool last_has_reachable_destination_ = true;
        std::vector<std::pair<int,int>> last_checked_pdes_;
        double working_grid_resolution_;
        bool publish_mapa_bvp_;
        
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
    std::shared_ptr<NavigationNode> node;
    try {
        node = std::make_shared<NavigationNode>();
    } catch (const std::invalid_argument &) {
        rclcpp::shutdown();
        return 1;  // the reason was already logged by the constructor
    }
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  rclcpp::shutdown();
  return 0;
}