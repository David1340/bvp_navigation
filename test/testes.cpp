#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <fstream>
#include <chrono>
#include <bvp_navigation/utils.hpp>
#include <bvp_navigation/potential_field_solver.hpp>


int main() {
    //Construção de mapa custom
    const int n = 200; //dimensão do mapa
    // Destino
    std::vector<std::pair<int,int>> Pdes;
    Pdes.emplace_back(n/2 + 1,n/2 +1);
    // example de matrix
    Eigen::MatrixXi  map = Eigen::MatrixXi::Ones(n,n);
    map.row(0) = Eigen::Matrix<int,1,n>::Zero();
    map.row(map.rows() - 1) = Eigen::Matrix<int,1,n>::Zero();
    map.col(0) = Eigen::Matrix<int,n,1>::Zero();
    map.col(map.cols() - 1) = Eigen::Matrix<int,n,1>::Zero();
    //Obstáculo
    map.block(10,10,10,10) = Eigen::MatrixXi::Zero(10,10);

    //Criandos os valores de J,Value

    Eigen::MatrixXd U = BVP(map, Pdes, 1.0);

    
    // Exporta como CSV
    std::ofstream file("C:/desenvolvimento/BVP/potencial.csv");
    if (!file.is_open()) {
        std::cerr << "Erro ao abrir o arquivo!\n";
        return 1;
    }
    for (int j = 0; j < U.rows(); j++) {
        for (int i = 0; i < U.cols(); i++) {
            file << U(j, i);
            if (i < U.cols() - 1) file << ",";
        }
        file << "\n";
    }
    file.close();


    // Exporta mapa como CSV
    
    file.open("C:/desenvolvimento/BVP/mapa.csv");
    if (!file.is_open()) {
        std::cerr << "Erro ao abrir o arquivo!\n";
        return 1;
    }
    for (int j = 0; j < map.rows(); j++) {
        for (int i = 0; i < map.cols(); i++) {
            file << map(j, i);
            if (i < map.cols() - 1) file << ",";
        }
        file << "\n";
    }
    file.close();
    std::cout << "Arquivos CSV exportados com sucesso!\n";
    
    return 0;   
}