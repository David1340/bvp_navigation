#include "bvp_navigation/potential_field_solver.hpp"
#include <bvp_navigation/utils.hpp>
#include <iostream>

Eigen::MatrixXd BVP(Eigen::MatrixXi& map, std::vector<std::pair<int,int>> Pdes, double k){
    //variables declaration
    std::vector<int> JA;
    std::vector<int> IA;
    std::vector<double> VA;
    std::vector<int> JB;
    std::vector<int> IB;
    std::vector<double> VB;

    //Coloca bordas de zeros ao redor do mapa
    Eigen::MatrixXi map_bordered = Eigen::MatrixXi::Zero(map.rows() + 2, map.cols() + 2);
    map_bordered.block(1,1,map.rows(),map.cols()) = map;
    for(size_t cont = 0; cont < Pdes.size(); cont ++){
        Pdes[cont].first += 1;
        Pdes[cont].second += 1;
        map_bordered(Pdes[cont].second,Pdes[cont].first) = 1;
    }
    
    //Construcao de JA,IA,VA,JB,IB,VB
    auto [indices, map_indices] = nonzero(map_bordered);

    const int N = indices.size();
    for (auto& [j, i] : indices){
        int Nc = count_zero_neighbors(map_bordered,j,i);
        int idc = map_indices(j,i);
        int idcn;

        if(Nc == 0){ //interior do dominio
            if(map_indices(j+1,i) != -1) {idcn = map_indices(j+1,i); JA.emplace_back(idc); IA.emplace_back(idcn); VA.emplace_back(k*0.25);}
            if(map_indices(j-1,i) != -1) {idcn = map_indices(j-1,i); JA.emplace_back(idc); IA.emplace_back(idcn); VA.emplace_back(k*0.25);}
            if(map_indices(j,i+1) != -1) {idcn = map_indices(j,i+1); JA.emplace_back(idc); IA.emplace_back(idcn); VA.emplace_back(k*0.25);}
            if(map_indices(j,i-1) != -1) {idcn = map_indices(j,i-1); JA.emplace_back(idc); IA.emplace_back(idcn); VA.emplace_back(k*0.25);}

        }else{ //contorno
            if(Nc == 1){//Dirchlet u = 0
                if(map_indices(j+1,i) == -1) {idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j-1,i) == -1) {idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j,i+1) == -1) {idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
                if(map_indices(j,i-1) == -1) {idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(0);}
            }else if(Nc == 2){
                if(map_indices(j-1,i) == -1 && map_indices(j+1,i) == -1){ // Aplico a equacao 1D como se estivesse no interior do dominio
                    idcn = map_indices(j,i+1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k*0.5);
                    idcn = map_indices(j,i-1); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k*0.5);
                }else if(map_indices(j,i-1) == -1 && map_indices(j,i+1) == -1){ // Aplico a equacao 1D como se estivesse no interior do dominio
                    idcn = map_indices(j+1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k*0.5);
                    idcn = map_indices(j-1,i); JB.emplace_back(idc); IB.emplace_back(idcn); VB.emplace_back(k*0.5);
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
        A.row(idc_desejado) *= 0.0;
       
        B.row(idc_desejado) *= 0.0;
        b[idc_desejado] = -1.0;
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