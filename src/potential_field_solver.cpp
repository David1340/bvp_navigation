#include "bvp_navigation/potential_field_solver.hpp"
#include <bvp_navigation/utils.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>


std::pair<std::vector<std::pair<int,int>>, Eigen::MatrixXi> domain(
    const Eigen::MatrixXi& mat)
{   
    std::vector<std::pair<int,int>> indices;
    Eigen::MatrixXi map_indices = Eigen::MatrixXi::Constant(mat.rows(), mat.cols(), -1); // -1: fora do sistema
    auto livre = [&mat](int j, int i){
        return j >= 0 && j < mat.rows() && i >= 0 && i < mat.cols() && mat(j,i) == 1;
    };
    int cont  = 0;
    // Percorre também a borda, para que todo vizinho de célula livre tenha índice
    for (int j = 0; j < mat.rows(); ++j){
        for (int i = 0; i < mat.cols(); ++i){
            if (livre(j,i) || livre(j-1,i) || livre(j+1,i) || livre(j,i-1) || livre(j,i+1)){
                indices.push_back({j, i});
                map_indices(j,i) = cont;
                cont ++;
            }
            
        }
    }
    return {indices, map_indices};
}

std::string checkSolverParameters(const std::string& solver_type, double k, double ep){
    std::ostringstream error;
    error.precision(10);  // so that e.g. k = 1.0000001 is not printed as 1.000000
    if (solver_type != "One-shot" && solver_type != "Gauss-Seidel") {
        error << "solver_type inválido: '" << solver_type << "' (use One-shot ou Gauss-Seidel). ";
    }
    // Written as !(valid) so that NaN is also rejected
    if (!(k > 0.0 && k <= 1.0)) {
        error << "constant_k = " << k << " fora da faixa 0 < k <= 1. ";
    }
    if (!(ep >= 0.0 && ep < 2.0)) {
        error << "ep = " << ep << " fora da faixa 0 <= ep < 2. ";
    }
    return error.str();
}

bool BVP_GS(Eigen::MatrixXi& map, Eigen::MatrixXd& U, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta, int max_iter, double tol){
    double vx = std::cos(theta);
    double vy = std::sin(theta); 
    Eigen::MatrixXd Pdes_mask = Eigen::MatrixXd::Zero(map.rows(), map.cols());
    double Umax = 0.0;
    double Umin = -1.0;
    
    for(const auto& p : Pdes){
        if(map(p.second,p.first) == 1){
           Pdes_mask(p.second, p.first) = 1;
            U(p.second,p.first) = Umin; 
        }
        
    }

    for(int j = 0; j < map.rows(); j ++){
        for(int i = 0; i < map.cols(); i ++){
            if(map(j,i) == 0){
                U(j,i) = Umax;
            }
        }
    }


    // Toda célula navegável é atualizada, exceto os destinos (valor fixo Umin).
    // O contorno (Umax) fica nos obstáculos e fora do mapa, como em BVP().
    std::vector<std::pair<int,int>> update_cells; //(j,i) em U_bordered
    update_cells.reserve(static_cast<size_t>(map.size()));

    for(int j = 0; j < map.rows(); j ++){
        for(int i = 0; i < map.cols(); i ++){
            if(map(j,i) == 1 && Pdes_mask(j,i) == 0){
                update_cells.push_back({j + 1, i + 1});
            }
        }
    }

    int cont;
    if(update_cells.empty()){
        return true;
    }

    //Coloca bordas com Umax ao redor de U
    Eigen::MatrixXd U_bordered = Eigen::MatrixXd::Constant(U.rows() + 2, U.cols() + 2, Umax);
    U_bordered.block(1,1,U.rows(),U.cols()) = U;

    for(cont = 0; cont < max_iter; cont ++){
        double diff_sq = 0.0;

        for(const auto& [j, i] : update_cells){
            const double prev_val = U_bordered(j,i);

            U_bordered(j,i) = k_*((0.25 + vy*ep/8)*U_bordered(j+1,i) + (0.25 - vy*ep/8)*U_bordered(j-1,i) +
                                  (0.25 + vx*ep/8)*U_bordered(j,i+1) + (0.25 - vx*ep/8)*U_bordered(j,i-1));

            const double delta = U_bordered(j,i) - prev_val;
            diff_sq += delta * delta;
        }

        const double diff_norm = std::sqrt(diff_sq);
        const double rel_change = diff_norm / static_cast<double>(update_cells.size());

        if(rel_change <= tol){
            break;
        }
    }
    U = U_bordered.block(1,1,U.rows(),U.cols()); //remove as bordas
    //std::cout << "Converged in " << cont << " iterations." << std::endl;
    bool converged = (cont < max_iter);
    return converged;
}

Eigen::MatrixXd alignField(const Eigen::MatrixXd& U, const std::vector<double>& old_origin,
    const std::vector<double>& new_origin, double resolution, Eigen::Index rows, Eigen::Index cols){
    Eigen::MatrixXd aligned = Eigen::MatrixXd::Zero(rows, cols);
    // Old cell (j, i) is new cell (j + dj, i + di)
    const Eigen::Index di = static_cast<Eigen::Index>(std::lround((old_origin[0] - new_origin[0]) / resolution));
    const Eigen::Index dj = static_cast<Eigen::Index>(std::lround((old_origin[1] - new_origin[1]) / resolution));
    // Overlap of both grids, in old-grid indices
    const Eigen::Index j0 = std::max<Eigen::Index>(0, -dj);
    const Eigen::Index i0 = std::max<Eigen::Index>(0, -di);
    const Eigen::Index j1 = std::min<Eigen::Index>(U.rows(), rows - dj);
    const Eigen::Index i1 = std::min<Eigen::Index>(U.cols(), cols - di);
    if (j1 > j0 && i1 > i0) {
        aligned.block(j0 + dj, i0 + di, j1 - j0, i1 - i0) = U.block(j0, i0, j1 - j0, i1 - i0);
    }
    return aligned;
}

bool BVP_GS_timed(Eigen::MatrixXi& map, Eigen::MatrixXd& U, const std::vector<std::pair<int,int>>& Pdes,
    double k_, const double ep, const double theta, int iter_chunk, double tol, double max_time_s){
    Eigen::MatrixXd U_new = Eigen::MatrixXd::Zero(map.rows(), map.cols());
    if (U.size() > 0) {
        const Eigen::Index copy_rows = std::min<Eigen::Index>(U.rows(), map.rows());
        const Eigen::Index copy_cols = std::min<Eigen::Index>(U.cols(), map.cols());
        U_new.block(0, 0, copy_rows, copy_cols) = U.block(0, 0, copy_rows, copy_cols);
    }
    U = std::move(U_new);

    const auto start = std::chrono::steady_clock::now();
    bool converged = false;
    while (!converged) {
        converged = BVP_GS(map, U, Pdes, k_, ep, theta, iter_chunk, tol);
        const auto now = std::chrono::steady_clock::now();
        const double elapsed_s = std::chrono::duration<double>(now - start).count();
        if (elapsed_s >= max_time_s) {
            break;
        }
    }
    return converged;
}

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta){
    Eigen::MatrixXd k = Eigen::MatrixXd::Ones(map.rows(), map.cols()) * k_;
    return BVP(map, Pdes, k, ep, theta);
}

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, 
    const Eigen::MatrixXd& k_, const double ep, const double theta){
    //variables declaration
    std::vector<int> JA;
    std::vector<int> IA;
    std::vector<double> VA;
    double vx = std::cos(theta);
    double vy = std::sin(theta);
    double Umax = 0.0;
    double Umin = -1.0;
    
    //Coloca bordas de zeros ao redor do mapa
    Eigen::MatrixXi map_bordered = Eigen::MatrixXi::Zero(map.rows() + 2, map.cols() + 2);
    Eigen::MatrixXd k = Eigen::MatrixXd::Ones(k_.rows() + 2, k_.cols() + 2);
    map_bordered.block(1,1,map.rows(),map.cols()) = map;
    k.block(1,1,k_.rows(),k_.cols()) = k_;
    for(size_t cont = 0; cont < Pdes.size(); cont ++){
        Pdes[cont].first += 1;
        Pdes[cont].second += 1;
    }
    
    //Construcao de JA,IA,VA
    auto [indices, map_indices] = domain(map_bordered);

    const int N = indices.size();
    Eigen::VectorXd b = Eigen::VectorXd::Zero(N);  // vetor nulo
    for (auto& [j, i] : indices){
        int idc = map_indices(j,i);
        int idcn;

        if(map_bordered(j,i) == 1){ //interior do dominio

            idcn = map_indices(j+1,i); JA.emplace_back(idc); IA.emplace_back(idcn); 
            VA.emplace_back(k(j,i)*(0.25 + vy*ep/8));

            idcn = map_indices(j-1,i); JA.emplace_back(idc); IA.emplace_back(idcn); 
            VA.emplace_back(k(j,i)*(0.25 - vy*ep/8));

            idcn = map_indices(j,i+1); JA.emplace_back(idc); IA.emplace_back(idcn); 
            VA.emplace_back(k(j,i)*(0.25 + vx*ep/8));

            idcn = map_indices(j,i-1); JA.emplace_back(idc); IA.emplace_back(idcn); 
            VA.emplace_back(k(j,i)*(0.25 - vx*ep/8));

        }else{ //contorno
            b(idc) = Umax;
        }
    }

    //Criando a matrix A e prenchendo b
    std::vector<Eigen::Triplet<double>> tripletsA; //(J,I,Value)
    Eigen::SparseMatrix<double> A(N, N);
    for (size_t cont = 0; cont < JA.size(); cont++){
        tripletsA.emplace_back(JA[cont], IA[cont], VA[cont]);
    }
    A.setFromTriplets(tripletsA.begin(), tripletsA.end());

    for(size_t cont = 0; cont < Pdes.size(); cont ++){
        int idc_desejado = map_indices(Pdes[cont].second,Pdes[cont].first);
        if(map_bordered(Pdes[cont].second,Pdes[cont].first) == 1){
            A.row(idc_desejado) *= 0.0;

            b[idc_desejado] = Umin;
        }
        
    }

    A.prune(0.0);  // limpa os zeros da estrutura

    Eigen::SparseMatrix<double>  I(N,N);
    I.setIdentity();                        // identidade esparsa
    Eigen::SparseMatrix<double> M(N,N);
    M = I - A;

    //Solucao do Sistema Mx = b (x = Ax + b)
    Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
    solver.compute(M);
    Eigen::VectorXd x = solver.solve(b);
    Eigen::MatrixXd U = Eigen::MatrixXd::Zero(map_bordered.rows(), map_bordered.cols());

    for (auto& [j, i] : indices){
        int idc = map_indices(j,i);
        if (j < 0 || j >= U.rows() || i < 0 || i >= U.cols()) {
            std::cout << "U inválido: j= " << j << " i= " << i << std::endl;
            std::cout << "rows " << U.rows() << "cols " << U.cols() << std::endl;
        }
        
        U(j,i) = x[idc];
    }



    U = U.block(1, 1, U.rows() - 2, U.cols() - 2).eval(); //remove as bordas

    return U;
}

std::vector<double> bilinearGradient(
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

    double gx21 = -(U(y1, x2 + 1) - U(y1, x2 - 1)) * 0.5;
    double gy21 = -(U(y1 + 1, x2) - U(y1 - 1, x2)) * 0.5;

    double gx12 = -(U(y2, x1 + 1) - U(y2, x1 - 1)) * 0.5;
    double gy12 = -(U(y2 + 1, x1) - U(y2 - 1, x1)) * 0.5;

    double gx22 = -(U(y2, x2 + 1) - U(y2, x2 - 1)) * 0.5;
    double gy22 = -(U(y2 + 1, x2) - U(y2 - 1, x2)) * 0.5;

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