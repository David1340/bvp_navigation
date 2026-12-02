#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <fstream>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <bvp_navigation/utils.hpp>
#include <bvp_navigation/potential_field_solver.hpp>
#include <cmath>
#include "map_loader.hpp"

int main() {
    try {
        //Construção de mapa custom
        /*
        const int n = 100; //dimensão do mapa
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
        map.block(15,25,10,10) = Eigen::MatrixXi::Zero(10,10);
        
        std::vector<std::pair<int, int>> Pdes;
        Pdes.emplace_back(map.cols() / 2, map.rows() / 2);
        */


        const std::string map_path = "src/bvp_navigation/test/maps/map1.bmp";
        Eigen::MatrixXi map = load_map_from_image(map_path);
        //map.block(0, 25, map.rows(),1) = Eigen::MatrixXi::Zero(map.rows(),1);
        std::vector<std::pair<int, int>> Pdes;
        Pdes.emplace_back(95, 14);
        Pdes.emplace_back(25, 90);
        

        const double pi = std::acos(-1.0);

        Eigen::MatrixXd U = Eigen::MatrixXd::Zero(map.rows(), map.cols());
        const auto t0 = std::chrono::high_resolution_clock::now();
        //U = BVP(map, Pdes, 0.8649, 1.0, -pi/2);
        bool converged = BVP_GS(map, U, Pdes, 0.8649, 1.0, -pi/2, 20000, 0.0);
        //std::cout << "Converged: " << std::boolalpha << converged << std::endl;
        const auto t1 = std::chrono::high_resolution_clock::now();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        std::cout << "Tempo BVP: " << elapsed_ms << " ms" << std::endl;
        

        std::filesystem::create_directories("src/bvp_navigation/test/results");

        std::ofstream file("src/bvp_navigation/test/results/potencial.csv");
        if (!file.is_open()) {
            std::cerr << "Erro ao abrir o arquivo src/bvp_navigation/test/results/potencial.csv!\n";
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

        file.open("src/bvp_navigation/test/results/mapa.csv");
        if (!file.is_open()) {
            std::cerr << "Erro ao abrir o arquivo src/bvp_navigation/test/results/mapa.csv!\n";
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
    } catch (const std::exception& ex) {
        std::cerr << "Erro: " << ex.what() << std::endl;
        return 1;
    }
}