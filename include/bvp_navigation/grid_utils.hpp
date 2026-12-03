#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

struct WorkingGridResult {
    Eigen::MatrixXi map;
    std::vector<std::pair<int, int>> unknown_cells;
    std::vector<double> origin;
    double resolution = 0.0;
};

inline WorkingGridResult buildWorkingGrid(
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
                const bool majority_unknown = (unknown_count >= free_count); // maioria decidde, o empate é dos desconhecidos
                if (collect_unknown && majority_unknown) {
                    out.unknown_cells.emplace_back(x, y);
                }
            }
        }
    }

    return out;
}

// Builds the message from a binary map: 0 (obstacle) -> 100, otherwise -> 0 (free).
inline nav_msgs::msg::OccupancyGrid toOccupancyGrid(
    const Eigen::MatrixXi& map,
    const std::vector<double>& origin,
    double resolution,
    const std::string& frame_id,
    const rclcpp::Time& stamp)
{
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.info.map_load_time = msg.header.stamp;
    msg.info.resolution = static_cast<float>(resolution);
    msg.info.width = static_cast<uint32_t>(map.cols());
    msg.info.height = static_cast<uint32_t>(map.rows());
    msg.info.origin.position.x = origin[0];
    msg.info.origin.position.y = origin[1];
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.x = 0.0;
    msg.info.origin.orientation.y = 0.0;
    msg.info.origin.orientation.z = 0.0;
    msg.info.origin.orientation.w = 1.0;

    msg.data.assign(msg.info.width * msg.info.height, 0);
    for (int y = 0; y < map.rows(); ++y) {
        for (int x = 0; x < map.cols(); ++x) {
            const size_t idx = static_cast<size_t>(y) * msg.info.width + static_cast<size_t>(x);
            if (map(y, x) == 0) {
                msg.data[idx] = 100;
            }
        }
    }

    return msg;
}

// Marks the scan hits (up to trust_range) as obstacles (0) in map and stores the
// time they were seen in last_seen. The grid grows if a hit falls outside it.
// Returns false, leaving the grid unchanged, if the scan has no valid hits.
inline bool addScanToGrid(
    const sensor_msgs::msg::LaserScan& scan,
    const tf2::Transform& scan_to_map,
    double resolution,
    double trust_range,
    double now,
    Eigen::MatrixXi& map,
    Eigen::MatrixXd& last_seen,
    std::vector<double>& origin)
{
    std::vector<std::pair<int, int>> obstacle_cells;
    obstacle_cells.reserve(scan.ranges.size());

    int min_x = std::numeric_limits<int>::max();
    int max_x = std::numeric_limits<int>::min();
    int min_y = std::numeric_limits<int>::max();
    int max_y = std::numeric_limits<int>::min();

    for (size_t k = 0; k < scan.ranges.size(); ++k) {
        const double r = scan.ranges[k];
        if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
            continue;
        }
        if (r > trust_range) {
            continue;
        }

        const double angle = scan.angle_min + static_cast<double>(k) * scan.angle_increment;
        const double scan_x = r * std::cos(angle);
        const double scan_y = r * std::sin(angle);

        // point in the laser frame
        tf2::Vector3 p_scan(scan_x, scan_y, 0.0);

        // point transformed into the map frame
        tf2::Vector3 p_map = scan_to_map * p_scan;

        const int map_x = static_cast<int>(std::floor((p_map.x() - origin[0]) / resolution));
        const int map_y = static_cast<int>(std::floor((p_map.y() - origin[1]) / resolution));

        obstacle_cells.emplace_back(map_x, map_y);
        min_x = std::min(min_x, map_x);
        max_x = std::max(max_x, map_x);
        min_y = std::min(min_y, map_y);
        max_y = std::max(max_y, map_y);
    }

    if (obstacle_cells.empty()) {
        return false;
    }

    const Eigen::Index pad_left = std::max<Eigen::Index>(0, -min_x);
    const Eigen::Index pad_right = std::max<Eigen::Index>(0, max_x - (map.cols() - 1));
    const Eigen::Index pad_bottom = std::max<Eigen::Index>(0, -min_y);
    const Eigen::Index pad_top = std::max<Eigen::Index>(0, max_y - (map.rows() - 1));

    if (pad_left > 0 || pad_right > 0 || pad_bottom > 0 || pad_top > 0) {
        Eigen::MatrixXi map_aux = Eigen::MatrixXi::Ones(
            map.rows() + pad_top + pad_bottom,
            map.cols() + pad_left + pad_right
        );
        Eigen::MatrixXd last_seen_aux = Eigen::MatrixXd::Zero(
            last_seen.rows() + pad_top + pad_bottom,
            last_seen.cols() + pad_left + pad_right
        );

        map_aux.block(pad_bottom, pad_left, map.rows(), map.cols()) = map;
        last_seen_aux.block(pad_bottom, pad_left, last_seen.rows(), last_seen.cols()) = last_seen;

        map = std::move(map_aux);
        last_seen = std::move(last_seen_aux);
        origin = std::vector<double>{
            origin[0] - pad_left * resolution,
            origin[1] - pad_bottom * resolution
        };
    }

    for (const auto & cell : obstacle_cells) {
        const int shifted_x = static_cast<int>(cell.first + pad_left);
        const int shifted_y = static_cast<int>(cell.second + pad_bottom);
        if (shifted_x >= 0 && shifted_x < map.cols() && shifted_y >= 0 && shifted_y < map.rows()) {
            map(shifted_y, shifted_x) = 0;
            last_seen(shifted_y, shifted_x) = now;
        }
    }

    return true;
}
