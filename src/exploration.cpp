#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <fstream>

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
#include <cstdint>
#include "std_srvs/srv/trigger.hpp"


using namespace std::chrono_literals;

namespace {

struct WorkingGridResult {
    Eigen::MatrixXi map;
    std::vector<std::pair<int, int>> unknown_cells;
    std::vector<double> origin;
    double resolution = 0.1;
};

WorkingGridResult buildWorkingGrid(
    const nav_msgs::msg::OccupancyGrid& msg,
    double requested_resolution,
    bool collect_unknown)
{
    WorkingGridResult out;
    const int src_w = static_cast<int>(msg.info.width);
    const int src_h = static_cast<int>(msg.info.height);
    const double src_res = static_cast<double>(msg.info.resolution);

    out.origin = std::vector<double>{msg.info.origin.position.x, msg.info.origin.position.y};
    out.resolution = src_res;

    if (src_w <= 0 || src_h <= 0 || src_res <= 0.0) {
        return out;
    }

    const double target_res = (requested_resolution > src_res) ? requested_resolution : src_res;
    out.resolution = target_res;

    if (std::abs(target_res - src_res) < 1e-12) {
        out.map = Eigen::MatrixXi::Ones(src_h, src_w);
        for (int y = 0; y < src_h; ++y) {
            for (int x = 0; x < src_w; ++x) {
                const int idx = y * src_w + x;
                const int8_t value = msg.data[idx];
                if (value == 100) {
                    out.map(y, x) = 0;
                } else if (collect_unknown && value == -1) {
                    out.unknown_cells.emplace_back(x, y);
                }
            }
        }
        return out;
    }

    const int dst_w = std::max(1, static_cast<int>(std::ceil((src_w * src_res) / target_res)));
    const int dst_h = std::max(1, static_cast<int>(std::ceil((src_h * src_res) / target_res)));

    out.map = Eigen::MatrixXi::Ones(dst_h, dst_w);
    if (collect_unknown) {
        out.unknown_cells.reserve(static_cast<size_t>(dst_h * dst_w / 4));
    }

    for (int y = 0; y < dst_h; ++y) {
        const int src_y0 = std::max(0, std::min(src_h - 1, static_cast<int>(std::floor((y * target_res) / src_res))));
        int src_y1 = std::max(src_y0 + 1, static_cast<int>(std::ceil(((y + 1) * target_res) / src_res)));
        src_y1 = std::min(src_h, src_y1);

        for (int x = 0; x < dst_w; ++x) {
            const int src_x0 = std::max(0, std::min(src_w - 1, static_cast<int>(std::floor((x * target_res) / src_res))));
            int src_x1 = std::max(src_x0 + 1, static_cast<int>(std::ceil(((x + 1) * target_res) / src_res)));
            src_x1 = std::min(src_w, src_x1);

            bool has_occupied = false;
            int unknown_count = 0;
            int free_count = 0;
            for (int yy = src_y0; yy < src_y1 && !has_occupied; ++yy) {
                for (int xx = src_x0; xx < src_x1; ++xx) {
                    const int idx = yy * src_w + xx;
                    const int8_t value = msg.data[idx];
                    if (value == 100) {
                        has_occupied = true;
                        break;
                    }
                    if (value == -1) {
                        unknown_count++;
                    } else {
                        free_count++;
                    }
                }
            }

            if (has_occupied) {
                out.map(y, x) = 0;
            } else {
                const bool majority_unknown = (unknown_count >= free_count);
                if (collect_unknown && majority_unknown) {
                    out.unknown_cells.emplace_back(x, y);
                }
            }
        }
    }

    return out;
}

}  // namespace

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

            nav_msgs::msg::OccupancyGrid mapa_bvp_msg;
            mapa_bvp_msg.header.stamp = this->now();
            mapa_bvp_msg.header.frame_id = map_frame_local;
            mapa_bvp_msg.info.map_load_time = mapa_bvp_msg.header.stamp;
            mapa_bvp_msg.info.resolution = static_cast<float>(resolution_local);
            mapa_bvp_msg.info.width = static_cast<uint32_t>(map_bvp_local.cols());
            mapa_bvp_msg.info.height = static_cast<uint32_t>(map_bvp_local.rows());
            mapa_bvp_msg.info.origin.position.x = origin_bvp_local[0];
            mapa_bvp_msg.info.origin.position.y = origin_bvp_local[1];
            mapa_bvp_msg.info.origin.position.z = 0.0;
            mapa_bvp_msg.info.origin.orientation.x = 0.0;
            mapa_bvp_msg.info.origin.orientation.y = 0.0;
            mapa_bvp_msg.info.origin.orientation.z = 0.0;
            mapa_bvp_msg.info.origin.orientation.w = 1.0;

            mapa_bvp_msg.data.assign(mapa_bvp_msg.info.width * mapa_bvp_msg.info.height, 0);
            for (int y = 0; y < map_bvp_local.rows(); ++y) {
                for (int x = 0; x < map_bvp_local.cols(); ++x) {
                    const size_t idx = static_cast<size_t>(y) * mapa_bvp_msg.info.width + static_cast<size_t>(x);
                    if (map_bvp_local(y, x) == 0) {
                        mapa_bvp_msg.data[idx] = 100;
                    }
                }
            }

            mapa_bvp_pub_->publish(mapa_bvp_msg);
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
            new_map_ = true;
            if (map_SLAM_.rows() != old_map_.rows() ||
                map_SLAM_.cols() != old_map_.cols() ||
                !map_SLAM_.cwiseEqual(old_map_).all())
            {
                //new_map_ = true;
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
            double resolution_local = 0.0;
            //bool should_recompute = false;

            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (map_SLAM_.size() == 0 ) {
                    RCLCPP_WARN(this->get_logger(), "Mapa está vazio: %s", map_SLAM_.size() == 0 ? "true" : "false");
                }

                /*should_recompute = (new_map_ || !U_converged_);
                if (!should_recompute) {
                    return;
                }*/
                //should_recompute = true;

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
                U_converged_ = converged_local;
                new_map_ = false;
                new_goal_ = false;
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

                    RCLCPP_INFO(this->get_logger(), "Missão concluída em %d s", static_cast<int>(finish_time_ - start_time_));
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
                        file2 << static_cast<int>(finish_time_ - start_time_) << "," << static_cast<int>(dist) << "\n";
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
                    double px = (pose_[0] - origin_map_bpv_local[0]) / resolution_local;
                    double py = (pose_[1] - origin_map_bpv_local[1]) / resolution_local;
                    int px_int = static_cast<int>(std::round(px));
                    int py_int = static_cast<int>(std::round(py));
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
                        {
                            std::lock_guard<std::mutex> lock(map_mutex_);
                            new_map_ = true;
                        }
                        msg_cmd_vel.linear.x = 0.0;
                        msg_cmd_vel.angular.z = 0.0;
                        cmd_vel_pub_->publish(msg_cmd_vel);
                        finalize_mission();
                        return;
                    }

                    if((norm <= threshold_gradient) && U_local(py_int, px_int) != -1.0){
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

                    if((norm <= threshold_gradient) && U_local(py_int, px_int) == -1.0){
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
    bool publish_mapa_bvp_;
    double working_grid_resolution_;
    double gs_max_time_s_;
    int gs_iter_chunk_;
    double gs_tol_;
    double reachable_check_period_s_;
    int reachable_check_every_n_calls_ = 20;
    int reachable_check_counter_ = 20;
    bool last_has_reachable_destination_ = true;
    bool U_converged_ = true;
    double trust_range_;
    std::vector<std::pair<int,int>> Pdes_;
    std::vector<double> pose_;
    double threshold_gradient;
    bool started_ = false;
    bool finished_ = false;
    bool zero_gradient_timeout_active_ = false;
    double zero_gradient_timeout_start_ = 0.0;
    double start_time_;
    double finish_time_;
    std::vector<std::pair<double,double>> trajetoria;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
    bool experiment_service;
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