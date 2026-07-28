#pragma once

#include <Eigen/Dense>
#include <vector>
#include <cmath>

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
