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

template <typename Derived>
int count_zero_neighbors(const Eigen::MatrixBase<Derived>& mat, int j, int i, double eps = 1e-9){
    int Nc = 0; 
    if (mat(j+1,i) == eps) { Nc++; }
    if (mat(j-1,i) == eps) { Nc++; }
    if (mat(j,i+1) == eps) { Nc++; }
    if (mat(j,i-1) == eps) { Nc++; }
    return Nc;
}

inline void normalize2D(double& x, double& y)
{
    double norm = std::hypot(x, y);

    if (norm > 1e-16)
    {
        x /= norm;
        y /= norm;
    }
    else //Ajustar isso depois
    {
        x = 0.0;
        y = 0.0;
    }
}

