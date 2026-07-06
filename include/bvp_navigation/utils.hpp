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

inline std::vector<double> bilinearGradient(
    const Eigen::MatrixXd& U,
    double px,
    double py)
{
    int x1 = static_cast<int>(std::floor(px));
    int y1 = static_cast<int>(std::floor(py));
    int x2 = x1 + 1;
    int y2 = y1 + 1;

    int H = U.rows();
    int W = U.cols();

    if (x1 < 1 || x2 >= W - 1 ||
        y1 < 1 || y2 >= H - 1)
    {
        return {0.0, 0.0};
    }

    double a1 = x2 - px;
    double a2 = px - x1;
    double b1 = y2 - py;
    double b2 = py - y1;

    // =========================
    // GRADIENTES BRUTOS
    // =========================

    double gx11 = -(U(y1, x1 + 1) - U(y1, x1 - 1)) * 0.5;
    double gy11 = -(U(y1 + 1, x1) - U(y1 - 1, x1)) * 0.5;
    normalize2D(gx11, gy11);

    double gx21 = -(U(y1, x2 + 1) - U(y1, x2 - 1)) * 0.5;
    double gy21 = -(U(y1 + 1, x2) - U(y1 - 1, x2)) * 0.5;
    normalize2D(gx21, gy21);

    double gx12 = -(U(y2, x1 + 1) - U(y2, x1 - 1)) * 0.5;
    double gy12 = -(U(y2 + 1, x1) - U(y2 - 1, x1)) * 0.5;
    normalize2D(gx12, gy12);

    double gx22 = -(U(y2, x2 + 1) - U(y2, x2 - 1)) * 0.5;
    double gy22 = -(U(y2 + 1, x2) - U(y2 - 1, x2)) * 0.5;
    normalize2D(gx22, gy22);

    // =========================
    // INTERPOLAÇÃO BILINEAR
    // =========================

    double gx =
        a1 * b1 * gx11 +
        a2 * b1 * gx21 +
        a1 * b2 * gx12 +
        a2 * b2 * gx22;

    double gy =
        a1 * b1 * gy11 +
        a2 * b1 * gy21 +
        a1 * b2 * gy12 +
        a2 * b2 * gy22;

    return {gx, gy};
}