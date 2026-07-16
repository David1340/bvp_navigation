#ifndef BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_
#define BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <utility>

Eigen::MatrixXd BVP_GS(Eigen::MatrixXi& map, Eigen::MatrixXd& U, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta, int max_iter, double tol);

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta);
Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    const Eigen::MatrixXd& k_, const double ep, const double theta);

std::vector<double> bilinearGradient( const Eigen::MatrixXd& U, double px, double py);
#endif