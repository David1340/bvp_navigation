#ifndef BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_
#define BVP_NAVIGATION__POTENTIAL_FIELD_SOLVER_HPP_

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <utility>

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>>& Pdes, double k);  

#endif