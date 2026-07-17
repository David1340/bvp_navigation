#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <vector>
#include <fstream>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <sstream>
#include <algorithm>
#include <cctype>
#include <bvp_navigation/utils.hpp>
#include <bvp_navigation/potential_field_solver.hpp>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>

struct MapMetadata {
    std::string image;
    std::string mode = "trinary";
    double resolution = 0.05;
    std::vector<double> origin{0.0, 0.0, 0.0};
    int negate = 0;
    double occupied_thresh = 0.65;
    double free_thresh = 0.25;
};

struct LoadedMap {
    Eigen::MatrixXi map;
    std::vector<std::pair<int, int>> pdes;
};

static std::string trim(const std::string& s)
{
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return "";
    }
    const auto last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

static std::vector<double> parse_origin_list(const std::string& value)
{
    const auto lb = value.find('[');
    const auto rb = value.find(']');
    if (lb == std::string::npos || rb == std::string::npos || rb <= lb) {
        throw std::runtime_error("Origem invalida no YAML. Esperado formato [x, y, yaw].");
    }

    std::string content = value.substr(lb + 1, rb - lb - 1);
    std::replace(content.begin(), content.end(), ',', ' ');
    std::istringstream iss(content);

    std::vector<double> origin;
    double v = 0.0;
    while (iss >> v) {
        origin.push_back(v);
    }

    if (origin.size() != 3) {
        throw std::runtime_error("Origem invalida no YAML. Esperado 3 valores [x, y, yaw].");
    }
    return origin;
}

static MapMetadata load_map_metadata(const std::string& yaml_path)
{
    std::ifstream yaml(yaml_path);
    if (!yaml.is_open()) {
        throw std::runtime_error("Nao foi possivel abrir o YAML: " + yaml_path);
    }

    MapMetadata meta;
    std::string line;
    while (std::getline(yaml, line)) {
        const auto hash_pos = line.find('#');
        if (hash_pos != std::string::npos) {
            line = line.substr(0, hash_pos);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }

        const auto colon = line.find(':');
        if (colon == std::string::npos) {
            continue;
        }

        const std::string key = trim(line.substr(0, colon));
        std::string value = trim(line.substr(colon + 1));
        if (!value.empty() && (value.front() == '"' || value.front() == '\'')) {
            value.erase(value.begin());
        }
        if (!value.empty() && (value.back() == '"' || value.back() == '\'')) {
            value.pop_back();
        }

        if (key == "image") {
            meta.image = value;
        } else if (key == "mode") {
            meta.mode = value;
        } else if (key == "resolution") {
            meta.resolution = std::stod(value);
        } else if (key == "origin") {
            meta.origin = parse_origin_list(value);
        } else if (key == "negate") {
            meta.negate = std::stoi(value);
        } else if (key == "occupied_thresh") {
            meta.occupied_thresh = std::stod(value);
        } else if (key == "free_thresh") {
            meta.free_thresh = std::stod(value);
        }
    }

    if (meta.image.empty()) {
        throw std::runtime_error("Campo 'image' nao encontrado no YAML.");
    }
    return meta;
}

static std::string resolve_image_path(const std::string& yaml_path, const std::string& image_field)
{
    namespace fs = std::filesystem;
    fs::path img_path(image_field);
    if (img_path.is_absolute()) {
        return img_path.string();
    }
    fs::path yaml_dir = fs::path(yaml_path).parent_path();
    return (yaml_dir / img_path).lexically_normal().string();
}

static LoadedMap load_map_from_yaml_pgm(const std::string& yaml_path)
{
    const MapMetadata meta = load_map_metadata(yaml_path);
    const std::string pgm_path = resolve_image_path(yaml_path, meta.image);

    cv::Mat image = cv::imread(pgm_path, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        throw std::runtime_error("Nao foi possivel abrir a imagem PGM: " + pgm_path);
    }

    LoadedMap result;
    result.map = Eigen::MatrixXi::Zero(image.rows, image.cols);
    const bool trinary_mode = (meta.mode == "trinary");
    for (int j = 0; j < image.rows; ++j) {
        for (int i = 0; i < image.cols; ++i) {
            const unsigned char pix = image.at<unsigned char>(j, i);

            if (trinary_mode) {
                if (pix == 0) {
                    result.map(j, i) = 0;
                } else if (pix == 205) {
                    result.map(j, i) = 1;
                    result.pdes.emplace_back(i, j);
                } else {
                    result.map(j, i) = 1;
                }
            } else {
                const double p = static_cast<double>(pix) / 255.0;
                const double occ = (meta.negate == 0) ? (1.0 - p) : p;

                if (occ > meta.occupied_thresh) {
                    result.map(j, i) = 0;
                } else {
                    result.map(j, i) = 1;
                    if (occ >= meta.free_thresh) {
                        result.pdes.emplace_back(i, j);
                    }
                }
            }
        }
    }

    return result;
}

int main()
{
    try {
        const std::string yaml_path = "src/bvp_navigation/test/maps/meu_mapa.yaml";
        const LoadedMap loaded = load_map_from_yaml_pgm(yaml_path);
        Eigen::MatrixXi map = loaded.map;
        const std::vector<std::pair<int, int>>& Pdes = loaded.pdes;

        if (Pdes.empty()) {
            throw std::runtime_error("Nenhuma celula desconhecida (occ = -1) encontrada para Pdes.");
        }

        for (const auto& p : Pdes) {
            if (p.first < 0 || p.first >= map.cols() || p.second < 0 || p.second >= map.rows()) {
                throw std::runtime_error("Ponto destino fora dos limites do mapa carregado.");
            }
        }

        const double pi = std::acos(-1.0);
        Eigen::MatrixXd U = Eigen::MatrixXd::Zero(map.rows(), map.cols());

        const auto t0 = std::chrono::high_resolution_clock::now();
        bool converged = BVP_GS(map, U, Pdes, 0.8649, 0.5, -pi / 2.0, 5000, 1e-30);
        const auto t1 = std::chrono::high_resolution_clock::now();

        std::cout << "Converged: " << std::boolalpha << converged << std::endl;
        std::cout << "Pdes desconhecidos: " << Pdes.size() << std::endl;
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        std::cout << "Tempo BVP: " << elapsed_ms << " ms" << std::endl;

        std::filesystem::create_directories("src/bvp_navigation/test/results");

        std::ofstream file("src/bvp_navigation/test/results/potencial.csv");
        if (!file.is_open()) {
            std::cerr << "Erro ao abrir src/bvp_navigation/test/results/potencial.csv" << std::endl;
            return 1;
        }
        for (int j = 0; j < U.rows(); ++j) {
            for (int i = 0; i < U.cols(); ++i) {
                file << U(j, i);
                if (i < U.cols() - 1) {
                    file << ",";
                }
            }
            file << "\n";
        }
        file.close();

        file.open("src/bvp_navigation/test/results/mapa.csv");
        if (!file.is_open()) {
            std::cerr << "Erro ao abrir src/bvp_navigation/test/results/mapa.csv" << std::endl;
            return 1;
        }
        for (int j = 0; j < map.rows(); ++j) {
            for (int i = 0; i < map.cols(); ++i) {
                file << map(j, i);
                if (i < map.cols() - 1) {
                    file << ",";
                }
            }
            file << "\n";
        }
        file.close();

        std::cout << "Arquivos CSV exportados com sucesso." << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Erro: " << ex.what() << std::endl;
        return 1;
    }
}