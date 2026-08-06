#pragma once

#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <queue>
#include <limits>
#include <cstdint>
#include <algorithm>

template <typename Derived>
std::pair<std::vector<std::pair<int,int>>, Eigen::MatrixXi> nonzero(
    const Eigen::MatrixBase<Derived>& mat,
    double eps = 1e-9)
{   
    std::vector<std::pair<int,int>> indices;
    Eigen::MatrixXi map_indices = Eigen::MatrixXi::Ones(mat.rows(), mat.cols());
    map_indices = -1 * map_indices;
    int cont  = 0;
    for (int j = 0; j < mat.rows(); ++j){
        for (int i = 0; i < mat.cols(); ++i){
            if (std::abs(mat(j,i)) > eps){
                indices.push_back({j, i});
                map_indices(j,i) = cont;
                cont ++;
            }
            
        }
    }
    return {indices, map_indices};
}

inline int count_zero_neighbors(const Eigen::MatrixXi& mat, int j, int i){
    int Nc = 0; 
    if (mat(j+1,i) == 0) { Nc++; }
    if (mat(j-1,i) == 0) { Nc++; }
    if (mat(j,i+1) == 0) { Nc++; }
    if (mat(j,i-1) == 0) { Nc++; }
    return Nc;
}

inline void normalize2D(double& x, double& y)
{
    double norm = std::hypot(x, y);

    x /= norm;
    y /= norm;

    if (!std::isfinite(x) || !std::isfinite(y))
    {
        x = 0.0;
        y = 0.0;
    }
}

inline bool hasObstacle4Neighbor(const Eigen::MatrixXi & map, int y, int x)
{
    static const int kDx[4] = {1, -1, 0, 0};
    static const int kDy[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; ++k) {
        const int nx = x + kDx[k];
        const int ny = y + kDy[k];
        if (ny >= 0 && ny < map.rows() && nx >= 0 && nx < map.cols() && map(ny, nx) == 0) {
            return true;
        }
    }
    return false;
}

inline bool hasReachableDestinationFromPose(
    const Eigen::MatrixXi & map_bvp,
    const std::vector<std::pair<int, int>> & pdes,
    double px,
    double py)
{
    if (map_bvp.size() == 0 || pdes.empty()) {
        return false;
    }

    const int rows = map_bvp.rows();
    const int cols = map_bvp.cols();

    int sx = static_cast<int>(std::round(px));
    int sy = static_cast<int>(std::round(py));
    sx = std::max(0, std::min(cols - 1, sx));
    sy = std::max(0, std::min(rows - 1, sy));

    if (map_bvp(sy, sx) != 1) {
        double best_d2 = std::numeric_limits<double>::infinity();
        int best_x = -1;
        int best_y = -1;
        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                if (map_bvp(y, x) != 1) {
                    continue;
                }
                const double dx = static_cast<double>(x) - px;
                const double dy = static_cast<double>(y) - py;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_x = x;
                    best_y = y;
                }
            }
        }
        if (best_x < 0 || best_y < 0) {
            return false;
        }
        sx = best_x;
        sy = best_y;
    }

    std::vector<uint8_t> destination_mask(static_cast<size_t>(rows * cols), 0);
    for (const auto & p : pdes) {
        const int x = p.first;
        const int y = p.second;
        if (x < 0 || x >= cols || y < 0 || y >= rows) {
            continue;
        }
        if (map_bvp(y, x) != 1) {
            continue;
        }
        if (hasObstacle4Neighbor(map_bvp, y, x)) {
            continue;
        }
        destination_mask[static_cast<size_t>(y * cols + x)] = 1;
    }

    if (destination_mask[static_cast<size_t>(sy * cols + sx)] == 1) {
        return true;
    }

    std::vector<uint8_t> visited(static_cast<size_t>(rows * cols), 0);
    std::queue<std::pair<int, int>> q;
    q.emplace(sx, sy);
    visited[static_cast<size_t>(sy * cols + sx)] = 1;

    static const int kDx[4] = {1, -1, 0, 0};
    static const int kDy[4] = {0, 0, 1, -1};

    while (!q.empty()) {
        const auto [cx, cy] = q.front();
        q.pop();

        for (int k = 0; k < 4; ++k) {
            const int nx = cx + kDx[k];
            const int ny = cy + kDy[k];
            if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) {
                continue;
            }
            if (map_bvp(ny, nx) != 1) {
                continue;
            }

            const size_t idx = static_cast<size_t>(ny * cols + nx);
            if (visited[idx]) {
                continue;
            }

            if (destination_mask[idx] == 1) {
                return true;
            }

            visited[idx] = 1;
            q.emplace(nx, ny);
        }
    }

    return false;
}
