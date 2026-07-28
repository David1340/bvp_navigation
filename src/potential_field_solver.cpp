#include "bvp_navigation/potential_field_solver.hpp"
#include <bvp_navigation/utils.hpp>
#include <iostream>


bool BVP_GS(Eigen::MatrixXi& map, Eigen::MatrixXd& U, std::vector<std::pair<int,int>> Pdes, 
    double k_, const double ep, const double theta, int max_iter, double tol){
    double vx = std::cos(theta);
    double vy = std::sin(theta); 
    Eigen::MatrixXd Pdes_mask = Eigen::MatrixXd::Zero(map.rows(), map.cols());
    
    for(const auto& p : Pdes){
        if(map(p.second,p.first) == 1){
           Pdes_mask(p.second, p.first) = 1;
            U(p.second,p.first) = -1; 
        }
        
    }

    for(int j = 0; j < map.rows(); j ++){
        for(int i = 0; i < map.cols(); i ++){
            if(map(j,i) == 0){
                U(j,i) = 0.0;
            }else if(i > 0 && i < map.cols() - 1 && j > 0 && j < map.rows() - 1){
                int Nc = count_zero_neighbors(map,j,i);
                if(Nc == 1){
                    const bool has_left2 = (i >= 2);
                    const bool has_right2 = (i + 2 < map.cols());
                    const bool has_down2 = (j >= 2);
                    const bool has_up2 = (j + 2 < map.rows());

                    const bool horizontal_corridor =
                        (has_right2 && (map(j,i+2) == 0 && map(j,i-1) == 0 && map(j,i+1) == 1)) ||
                        (has_left2 && (map(j,i-2) == 0 && map(j,i+1) == 0 && map(j,i-1) == 1));

                    const bool vertical_corridor =
                        (has_up2 && (map(j+2,i) == 0 && map(j-1,i) == 0 && map(j+1,i) == 1)) ||
                        (has_down2 && (map(j-2,i) == 0 && map(j+1,i) == 0 && map(j-1,i) == 1));

                    if((j == 0) || (j ==  map.rows() )){
                        U(j,i) = 0;
                    }else if((i == 0) || (i ==  map.cols() )){
                        U(j,i) = 0;
                    }else if(horizontal_corridor){
                       //não faz nada, pois é corredor
                    }else if(vertical_corridor){
                        //não faz nada, pois é corredor
                    }else{
                        U(j,i) = 0;
                    }              
                }else if(Nc == 3){
                    U(j,i) = 0;
                }else if(Nc == 2 && (map(j-1,i) != map(j+1,i))){ //não é corredor
                    U(j,i) = 0;
                }
            }
        }
    }

    struct UpdateCell {
        int j;
        int i;
        int mode;
    };

    // mode: 0 -> standard update, 1 -> horizontal (left/right), 2 -> vertical (up/down)
    std::vector<UpdateCell> update_cells;
    update_cells.reserve(static_cast<size_t>(map.rows() * map.cols() / 2)); //chute

    for(int j = 1; j < map.rows() - 1; j ++){
        for(int i = 1; i < map.cols() - 1; i ++){
            if(map(j,i) == 0 || Pdes_mask(j,i) == 1){
                continue;
            }

            int Nc = count_zero_neighbors(map,j,i);
            if(Nc == 0){
                update_cells.push_back({j, i, 0});
            }else if(Nc == 1){
                bool use_standard = false;

                if((j < map.rows() - 2) && (j > 2)){
                    if((map(j+2,i) == 0 && map(j-1,i) == 0) ||
                       (map(j-2,i) == 0 && map(j+1,i) == 0)){
                        use_standard = true;
                    }
                }

                if((i < map.cols() - 2) && (i > 2)){
                    if((map(j,i+2) == 0 && map(j,i-1) == 0) ||
                       (map(j,i-2) == 0 && map(j,i+1) == 0)){
                        use_standard = true;
                    }
                }

                if(use_standard){
                    update_cells.push_back({j, i, 0});
                }
            }else if(Nc == 2){
                if(map(j-1,i) == 0 && map(j+1,i) == 0){
                    update_cells.push_back({j, i, 1});
                }else if(map(j,i-1) == 0 && map(j,i+1) == 0){
                    update_cells.push_back({j, i, 2});
                }
            }
        }
    }

    int cont;
    if(update_cells.empty()){
        return true;
    }

    for(cont = 0; cont < max_iter; cont ++){
        double diff_sq = 0.0;

        for(const auto& cell : update_cells){
            const int j = cell.j;
            const int i = cell.i;
            const double prev_val = U(j,i);

            if(cell.mode == 0){
                U(j,i) = k_*((0.25 + vy*ep/8)*U(j+1,i) + (0.25 - vy*ep/8)*U(j-1,i) +
                             (0.25 + vx*ep/8)*U(j,i+1) + (0.25 - vx*ep/8)*U(j,i-1));
            }else if(cell.mode == 1){
                U(j,i) = k_*(0.5*U(j,i+1) + 0.5*U(j,i-1));
            }else if(cell.mode == 2){
                U(j,i) = k_*(0.5*U(j+1,i) + 0.5*U(j-1,i));
            }

            const double delta = U(j,i) - prev_val;
            diff_sq += delta * delta;
        }

        const double diff_norm = std::sqrt(diff_sq);
        const double rel_change = diff_norm / static_cast<double>(update_cells.size());

        if(rel_change <= tol){
            break;
        }
    }
    //std::cout << "Converged in " << cont << " iterations." << std::endl;
    bool converged = (cont < max_iter);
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
    std::vector<int> JB;
    std::vector<int> IB;
    std::vector<double> VB;
    double vx = std::cos(theta);
    double vy = std::sin(theta);
    
    //Coloca bordas de zeros ao redor do mapa
    Eigen::MatrixXi map_bordered = Eigen::MatrixXi::Zero(map.rows() + 2, map.cols() + 2);
    Eigen::MatrixXd k = Eigen::MatrixXd::Ones(k_.rows() + 2, k_.cols() + 2);
    map_bordered.block(1,1,map.rows(),map.cols()) = map;
    k.block(1,1,k_.rows(),k_.cols()) = k_;
    for(size_t cont = 0; cont < Pdes.size(); cont ++){
        Pdes[cont].first += 1;
        Pdes[cont].second += 1;
    }
    
    //Construcao de JA,IA,VA,JB,IB,VB
    auto [indices, map_indices] = nonzero(map_bordered);

    const int N = indices.size();
    for (auto& [j, i] : indices){
        int Nc = count_zero_neighbors(map_bordered,j,i);
        int idc = map_indices(j,i);
        int idcn;

        if(Nc == 0){ //interior do dominio
            if(map_indices(j+1,i) != -1) {
                idcn = map_indices(j+1,i); JA.emplace_back(idc); IA.emplace_back(idcn); 
                VA.emplace_back(k(j,i)*(0.25 + vy*ep/8));}
            if(map_indices(j-1,i) != -1) {
                idcn = map_indices(j-1,i); 
                JA.emplace_back(idc); 
                IA.emplace_back(idcn); 
                VA.emplace_back(k(j,i)*(0.25 - vy*ep/8));}
            if(map_indices(j,i+1) != -1) {
                idcn = map_indices(j,i+1); JA.emplace_back(idc); IA.emplace_back(idcn); 
                VA.emplace_back(k(j,i)*(0.25 + vx*ep/8));}
            if(map_indices(j,i-1) != -1) {
                idcn = map_indices(j,i-1); JA.emplace_back(idc); IA.emplace_back(idcn); VA.emplace_back(k(j,i)*(0.25 - vx*ep/8));}

        }else{ //contorno
            if(Nc == 1){//Dirchlet u = 0
                if(map_indices(j+1,i) == -1) {idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j-1,i) == -1) {idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j,i+1) == -1) {idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j,i-1) == -1) {idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
            }else if(Nc == 2){
                if(map_indices(j-1,i) == -1 && map_indices(j+1,i) == -1){ // Aplico a equacao 1D como se estivesse no interior do dominio
                    idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k(j,i)*0.5);
                    idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k(j,i)*0.5);
                }else if(map_indices(j,i-1) == -1 && map_indices(j,i+1) == -1){ // Aplico a equacao 1D como se estivesse no interior do dominio
                    idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k(j,i)*0.5);
                    idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k(j,i)*0.5);
                }else{ //Contorno
                    if(map_indices(j+1,i) == -1) {idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                    if(map_indices(j-1,i) == -1) {idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                    if(map_indices(j,i+1) == -1) {idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                    if(map_indices(j,i-1) == -1) {idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                }
            }else{
                if(map_indices(j+1,i) != -1) {idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(1);}
                if(map_indices(j-1,i) != -1) {idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(1);}
                if(map_indices(j,i+1) != -1) {idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(1);}
                if(map_indices(j,i-1) != -1) {idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(1);}
            }
        }
    }

    //Criando a matrix A
    std::vector<Eigen::Triplet<double>> tripletsA; //(J,I,Value)
    Eigen::SparseMatrix<double> A(N, N);
    for (size_t cont = 0; cont < JA.size(); cont++){
        tripletsA.emplace_back(JA[cont], IA[cont], VA[cont]);
    }
    A.setFromTriplets(tripletsA.begin(), tripletsA.end());

    //Criando a matrix B
    std::vector<Eigen::Triplet<double>> tripletsB; //(J,I,Value)
    Eigen::SparseMatrix<double> B(N, N);
    for (size_t cont = 0; cont < JB.size(); cont++){
        tripletsB.emplace_back(JB[cont], IB[cont], VB[cont]);
    }
    B.setFromTriplets(tripletsB.begin(), tripletsB.end());


    Eigen::VectorXd b = Eigen::VectorXd::Zero(N);  // vetor nulo
    std::vector<int> indices_desejados;
    for(size_t cont = 0; cont < Pdes.size(); cont ++){
        int idc_desejado = map_indices(Pdes[cont].second,Pdes[cont].first);
        if(map_bordered(Pdes[cont].second,Pdes[cont].first) == 1){
            A.row(idc_desejado) *= 0.0;
            B.row(idc_desejado) *= 0.0;
            b[idc_desejado] = -1.0;
        }
        
    }

    A.prune(0.0);  // limpa os zeros da estrutura
    B.prune(0.0);  // limpa os zeros da estrutura

    Eigen::SparseMatrix<double>  I(N,N);
    I.setIdentity();                        // identidade esparsa
    Eigen::SparseMatrix<double> M(N,N);
    M = I - A - B;
    Eigen::SparseMatrix<double> diff = M - Eigen::SparseMatrix<double>(M.transpose());

    //Solucao do Sistema Mx = b (x = Ax + Bx + b)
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