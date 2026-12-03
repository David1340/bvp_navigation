#ifndef BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_
#define BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <utility>

bool BVP_GS(Eigen::MatrixXi& map, Eigen::MatrixXd& U, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta, int max_iter, double tol);

// Runs BVP_GS in chunks until it converges or max_time_s is exceeded.
// On entry U holds the previous field (may be empty or have another size);
// on exit it has the size of map. Returns true if it converged.
bool BVP_GS_timed(Eigen::MatrixXi& map, Eigen::MatrixXd& U, const std::vector<std::pair<int,int>>& Pdes,
    double k_, const double ep, const double theta, int iter_chunk, double tol, double max_time_s);

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta);
Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    const Eigen::MatrixXd& k_, const double ep, const double theta);

std::vector<double> bilinearGradient( const Eigen::MatrixXd& U, double px, double py);
#endif