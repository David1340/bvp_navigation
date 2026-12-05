#include <Eigen/Dense>
#include <vector>
#include <fstream>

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
#include "std_srvs/srv/trigger.hpp"


using namespace std::chrono_literals;

// Minimum interval between repetitions of periodic log messages
constexpr int kLogThrottleMs = 5000;

class ExplorationNode : public rclcpp::Node
{
    public:
        ExplorationNode()
        : Node("exploration_BVP")
        {  
            Vmax_ = this->declare_parameter("linear_max_velocity", 0.2457);
            Wmax_ = this->declare_parameter("angular_max_velocity", 3.7655);
            k_ = this->declare_parameter("constant_k", 1.0);
            time_scan_expiration_ = this->declare_parameter("time_scan_expiration", 5.0);
            trust_range_ = this->declare_parameter("trust_range", 3.0);
            theta_ = this->declare_parameter("theta", 0.0);
            ep_ = this->declare_parameter("ep", 0.0);
            threshold_gradient = this->declare_parameter("threshold_gradient", 1e-9);
            solver_type_ = this->declare_parameter("solver_type", "One-shot");
            publish_mapa_bvp_ = this->declare_parameter("publish_mapa_bvp", true);
            working_grid_resolution_ = this->declare_parameter("working_grid_resolution", 0.2);
            gs_max_time_s_ = this->declare_parameter("gs_max_time_s", 0.18);
            gs_iter_chunk_ = this->declare_parameter("gs_iter_chunk", 200);
            gs_tol_ = this->declare_parameter("gs_tol", 1e-30);
            reachable_check_period_s_ = this->declare_parameter("reachable_check_period_s", 1.0);
            experiment_service = this->declare_parameter("experiment_service", false);
            if (working_grid_resolution_ <= 0.0) {
                RCLCPP_WARN(this->get_logger(), "working_grid_resolution <= 0.0. Using map native resolution.");
            }
            // Stop the node on invalid solver parameters
            const std::string param_error = checkSolverParameters(solver_type_, k_, ep_);
            if (!param_error.empty()) {
                RCLCPP_FATAL(this->get_logger(), "Parâmetros inválidos: %s", param_error.c_str());
                throw std::invalid_argument(param_error);
            }
            if(gs_max_time_s_ > 0.18){
                gs_max_time_s_ = 0.18;
                RCLCPP_WARN(this->get_logger(), "gs_max_time_s is too high, setting to 0.18");

            }
            if (reachable_check_period_s_ <= 0.0) {
                reachable_check_period_s_ = 1.0;
                RCLCPP_WARN(this->get_logger(), "reachable_check_period_s <= 0.0, setting to 1.0s");
            }

            constexpr double kCmdVelPeriodS = 0.05;
            reachable_check_every_n_calls_ = std::max<int>(
                1, static_cast<int>(std::lround(reachable_check_period_s_ / kCmdVelPeriodS)));
            reachable_check_counter_ = reachable_check_every_n_calls_;
            RCLCPP_INFO(this->get_logger(), "Parameters:\n"
                                            "linear_max_velocity = %.4f,\n"
                                            "angular_max_velocity = %.4f,\n" 
                                            "constant_k = %.4f.\n" 
                                            "time_scan_expiration = %.4f.\n"
                                            "trust_range = %.4f.\n"
                                            "theta = %.4f.\n"
                                            "ep = %.4f.\n"
                                            "threshold_gradient = %.3e.\n"
                                            "solver_type = %s.\n"
                                            "publish_mapa_bvp = %s.\n"
                                            "working_grid_resolution = %.4f.\n"
                                            "gs_max_time_s = %.4f.\n"
                                            "gs_iter_chunk = %d.\n"
                                            "gs_tol = %.3e.\n"
                                            "reachable_check_period_s = %.3f (a cada %d callbacks).\n",
                                            Vmax_, Wmax_, k_, time_scan_expiration_, trust_range_, theta_, ep_, threshold_gradient,
                                            solver_type_.c_str(), publish_mapa_bvp_ ? "true" : "false", working_grid_resolution_,
                                            gs_max_time_s_, gs_iter_chunk_, gs_tol_,
                                            reachable_check_period_s_, reachable_check_every_n_calls_);
            std::this_thread::sleep_for(std::chrono::seconds(3));

            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            cmd_vel_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            potential_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            scan_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10); 
            mapa_bvp_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
                "mapa_bvp", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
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
            if(experiment_service)
            {
                client_ = this->create_client<std_srvs::srv::Trigger>( "/finish_experiment");
                while (!client_->wait_for_service(std::chrono::seconds(1))) {
                    RCLCPP_WARN(get_logger(), "Aguardando ExperimentManager...");
                }
            }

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

            // Map publishing now occurs only from the BVP map in updatePotential.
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
        
        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            const WorkingGridResult converted = buildWorkingGrid(*msg, working_grid_resolution_, true);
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
            Pdes_ = converted.unknown_cells;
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
            std::vector<double> origin_map_local;
            std::vector<double> origin_scan_local;
            std::vector<std::pair<int,int>> pdes_local;
            Eigen::MatrixXd U_previous;
            std::vector<double> origin_previous;  // origin of the grid of U_previous
            double resolution_local = 0.0;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_SLAM_.size() == 0 ) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs, "Mapa está vazio: %s", map_SLAM_.size() == 0 ? "true" : "false");
                    return;
                }

                map_slam_local = map_SLAM_;
                map_scan_local = map_SCAN_;
                last_seen_scan_local = last_seen_SCAN_;
                origin_map_local = originMap_;
                origin_scan_local = originScan_;
                pdes_local = Pdes_;
                U_previous = U;
                origin_previous = originMap_BPV_;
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
                        const int j_bvp = static_cast<int>(std::round((j_scan - origin_map_bpv_local[1]) / resolution_local));
                        const int i_bvp = static_cast<int>(std::round((i_scan - origin_map_bpv_local[0]) / resolution_local));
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
                const auto start = std::chrono::steady_clock::now();
                // Warm start: put the previous field at the same world position on the new grid
                if (U_previous.size() > 0 && origin_previous.size() == 2) {
                    U_previous = alignField(U_previous, origin_previous, origin_map_bpv_local, resolution_local,
                                            map_bvp_local.rows(), map_bvp_local.cols());
                }
                U_local = std::move(U_previous);
                converged_local = BVP_GS_timed(map_bvp_local, U_local, pdes_local, k_, ep_, theta_,
                                               gs_iter_chunk_, gs_tol_, gs_max_time_s_);
                const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

                if (!converged_local) {
                    RCLCPP_DEBUG(this->get_logger(),
                        "Gauss-Seidel não convergiu no orçamento de tempo (%.4f s). Continuará no próximo ciclo.",
                        gs_max_time_s_);
                }else{
                    RCLCPP_DEBUG(this->get_logger(),
                        "Convergiu em (%f s)",elapsed_s);
                }

            }

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_BVP_ = std::move(map_bvp_local);
                originMap_BPV_ = std::move(origin_map_bpv_local);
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
                std::vector<std::pair<int,int>> pdes_local;
                Eigen::MatrixXi map_bvp_local;
                std::vector<double> origin_map_bpv_local;
                double resolution_local = 0.0;
                {
                    std::lock_guard<std::mutex> lock(map_mutex_);
                    pose_ = std::vector<double>{x, y, yaw};
                    U_local = U;
                    pdes_local = Pdes_;
                    map_bvp_local = map_BVP_;
                    origin_map_bpv_local = originMap_BPV_;
                    resolution_local = resolution_;
                }

                auto finalize_mission = [&]() {
                    if (finished_) {
                        return;
                    }

                    finished_ = true;
                    finish_time_ = this->now().seconds();
                    // Mission never started (no normal command was sent): report zero duration
                    const double duration = started_ ? finish_time_ - start_time_ : 0.0;
                    if (!started_) {
                        RCLCPP_WARN(this->get_logger(), "Missão encerrada antes de o robô começar a se mover.");
                    }

                    RCLCPP_INFO(this->get_logger(), "Missão concluída em %d s", static_cast<int>(duration));
                    double dist = 0.0;
                    for(size_t i = 1; i < trajetoria.size(); ++i){
                        const double dx = trajetoria[i].first - trajetoria[i-1].first;
                        const double dy = trajetoria[i].second - trajetoria[i-1].second;
                        dist += std::hypot(dx, dy);
                    }
                    RCLCPP_INFO(this->get_logger(), "Distância percorrida: %.d m", static_cast<int>(dist));

                    std::ofstream file("src/bvp_navigation/test/results/last_experiment/trajetoria.txt");
                    if (file.is_open()) {
                        for (const auto &point : trajetoria) {
                            file << point.first << "," << point.second << "\n";
                        }
                        file.close();
                        RCLCPP_INFO(this->get_logger(), "Trajetória salva em src/bvp_navigation/test/results/last_experiment/trajetoria.txt");
                    }

                    std::ofstream file2("src/bvp_navigation/test/results/last_experiment/metricas.txt", std::ios::app);
                    if (file2.is_open()) {
                        file2 << static_cast<int>(duration) << "," << static_cast<int>(dist) << "\n";
                        file2.close();

                        RCLCPP_INFO(this->get_logger(),
                                    "Métricas adicionadas em src/bvp_navigation/test/results/last_experiment/metricas.txt");
                    } else{
                        RCLCPP_ERROR(this->get_logger(),
                                    "Não foi possível abrir o arquivo.");
                    }

                    if(experiment_service){
                        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
                        client_->async_send_request(request);
                    }
                };

                if(U_local.size() > 0 && !pdes_local.empty() && origin_map_bpv_local.size() == 2 && resolution_local > 0.0 && map_bvp_local.size() > 0){
                    auto msg_cmd_vel = geometry_msgs::msg::Twist();
                    double px = worldToGridIndex(pose_[0], origin_map_bpv_local[0], resolution_local);
                    double py = worldToGridIndex(pose_[1], origin_map_bpv_local[1], resolution_local);
                    int px_int = static_cast<int>(std::round(px));
                    int py_int = static_cast<int>(std::round(py));
                    // Read U only if the robot's cell exists in the grid
                    const bool inside = px_int >= 0 && px_int < U_local.cols() && py_int >= 0 && py_int < U_local.rows();
                    const bool on_destination = inside && U_local(py_int, px_int) == -1.0;
                    trajetoria.emplace_back(pose_[0], pose_[1]);
                    std::vector<double> grad = bilinearGradient(U_local, px, py);

                    if (reachable_check_counter_ >= reachable_check_every_n_calls_) {
                        last_has_reachable_destination_ =
                            hasReachableDestinationFromPose(map_bvp_local, pdes_local, px, py);
                        reachable_check_counter_ = 0;
                    }
                    reachable_check_counter_++;
                    const bool has_reachable_destination = last_has_reachable_destination_;
                    const double now_s = this->now().seconds();
                    constexpr double kZeroGradientTimeoutS = 10.0;

                    const double norm = std::hypot(grad[0], grad[1]);
                    RCLCPP_DEBUG(this->get_logger(), "norma do gradiente: %.3e, destino alcancavel: %s",
                                 norm, has_reachable_destination ? "true" : "false");
                    if(!has_reachable_destination){
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        finalize_mission();
                        return;
                    }

                    if((norm <= threshold_gradient) && !on_destination){
                        if (!zero_gradient_timeout_active_) {
                            zero_gradient_timeout_active_ = true;
                            zero_gradient_timeout_start_ = now_s;
                            RCLCPP_WARN(this->get_logger(),
                                        "Gradiente nulo (%.1e <= %.1e). Aguardando até 10 s antes de encerrar.",
                                        norm, threshold_gradient);
                        }

                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);

                        if ((now_s - zero_gradient_timeout_start_) >= kZeroGradientTimeoutS) {
                            finalize_mission();
                        }

                        return;
                    }

                    zero_gradient_timeout_active_ = false;

                    if((norm <= threshold_gradient) && on_destination){
                        msg_cmd_vel.linear.x = 0.5*Vmax_;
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
                    if(!started_) {started_ = true; start_time_ = this->now().seconds();}
                    
                }else{
                    finished_ = false;
                }

            }
            catch (tf2::TransformException &ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogThrottleMs, "%s", ex.what());
            }

        }
        
    //ROS2 parameters
    double k_;
    double ep_;
    double theta_;
    double Vmax_;
    double Wmax_;
    double time_scan_expiration_;
    double kw = 1.0;
    //Publisher and subscribers
    rclcpp::TimerBase::SharedPtr cmd_vel_timer_;
    rclcpp::TimerBase::SharedPtr potential_timer_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr mapa_bvp_pub_;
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
    std::vector<double> originMap_;
    std::vector<double> originScan_;
    std::vector<double> originMap_BPV_;
    Eigen::MatrixXd U;
    std::mutex map_mutex_;
    double resolution_;
    std::string map_frame_;
    std::string solver_type_;
    bool publish_mapa_bvp_;
    double working_grid_resolution_;
    double gs_max_time_s_;
    int gs_iter_chunk_;
    double gs_tol_;
    double reachable_check_period_s_;
    int reachable_check_every_n_calls_ = 20;
    int reachable_check_counter_ = 20;
    bool last_has_reachable_destination_ = true;
    double trust_range_;
    std::vector<std::pair<int,int>> Pdes_;
    std::vector<double> pose_;
    double threshold_gradient;
    bool started_ = false;
    bool finished_ = false;
    bool zero_gradient_timeout_active_ = false;
    double zero_gradient_timeout_start_ = 0.0;
    double start_time_ = 0.0;
    double finish_time_ = 0.0;
    std::vector<std::pair<double,double>> trajetoria;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
    bool experiment_service;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
    std::shared_ptr<ExplorationNode> node;
    try {
        node = std::make_shared<ExplorationNode>();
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