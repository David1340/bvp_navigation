// Testes de regressão dos solvers (One-shot e Gauss-Seidel) nos mapas 1, 2 e 3.
//
// Os parâmetros são cópias dos YAML de config/ (blocos navigation_BVP e
// exploration_BVP). Ficam fixos aqui para que ajustar um experimento não
// quebre os testes.
//
// Os valores de referência são amostras do campo (a cada 10 células). Só devem
// ser regerados após uma mudança intencional no resultado do solver:
//   ./build/bvp_navigation/test_solver --gtest_also_run_disabled_tests
//       --gtest_filter='*DISABLED_GerarReferencia'
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <bvp_navigation/potential_field_solver.hpp>
#include <bvp_navigation/utils.hpp>

#include "map_loader.hpp"

namespace {

using Cells = std::vector<std::pair<int, int>>;  // (x, y)

struct Config {
    const char* name;
    double k;
    double ep;
    double theta;
};

const double kPi = std::acos(-1.0);

const std::vector<Config> kConfigs = {
    {"Laplace", 1.0, 0.0, 0.0},                // Laplace.yaml (os dois nós)
    {"HSP", 0.8649, 0.0, 0.0},                 // HSP.yaml (os dois nós)
    {"oriented_navigation", 1.0, 0.5, 0.0},    // oriented.yaml
    {"oriented_exploration", 1.0, 1.0, 0.0},
    {"best_navigation", 0.8649, 0.5, 0.0},     // best.yaml
    {"best_exploration", 0.8649, 1.0, 0.0},
    // Os YAML usam theta = 0; estes casos exercitam o termo vy.
    // -pi/2: só vy (como em testes.cpp); pi/3: vx e vy juntos.
    {"oriented_navigation_theta_m90", 1.0, 0.5, -kPi / 2},
    {"oriented_exploration_theta_m90", 1.0, 1.0, -kPi / 2},
    {"best_navigation_theta_m90", 0.8649, 0.5, -kPi / 2},
    {"best_exploration_theta_m90", 0.8649, 1.0, -kPi / 2},
    {"oriented_exploration_theta_60", 1.0, 1.0, kPi / 3},
    {"best_exploration_theta_60", 0.8649, 1.0, kPi / 3},
};

const std::string kReferencePath = std::string(TEST_DIR) + "/reference/field_samples.txt";
const Cells kGoals = {{95, 14}, {25, 90}};  // os mesmos de testes.cpp
constexpr int kMapSize = 100;

// tol = 0: o GS para quando a variação calculada é exatamente nula
constexpr int kGsMaxIter = 40000;
constexpr double kGsTol = 0.0;

// Tolerâncias relativas: longe dos destinos |U| chega a 1e-54, e um erro
// absoluto pequeno não garantiria a direção do gradiente.
constexpr double kRelTol = 1e-10;

Eigen::MatrixXi loadMap(int number) {
    return load_map_from_image(std::string(TEST_DIR) + "/maps/map" + std::to_string(number) + ".bmp");
}

// Cada campo é resolvido uma única vez e reutilizado entre os testes (sem
// otimização, o GS com Laplace leva dezenas de segundos)
using FieldCache = std::map<std::pair<int, std::string>, Eigen::MatrixXd>;

const Eigen::MatrixXd& solveOneShot(int map_number, const Config& c) {
    static FieldCache cache;
    const auto key = std::make_pair(map_number, std::string(c.name));
    auto it = cache.find(key);
    if (it == cache.end()) {
        Eigen::MatrixXi map = loadMap(map_number);
        it = cache.emplace(key, BVP(map, kGoals, c.k, c.ep, c.theta)).first;
    }
    return it->second;
}

const Eigen::MatrixXd& solveGaussSeidel(int map_number, const Config& c) {
    static FieldCache cache;
    const auto key = std::make_pair(map_number, std::string(c.name));
    auto it = cache.find(key);
    if (it == cache.end()) {
        Eigen::MatrixXi map = loadMap(map_number);
        Eigen::MatrixXd U = Eigen::MatrixXd::Zero(map.rows(), map.cols());
        EXPECT_TRUE(BVP_GS(map, U, kGoals, c.k, c.ep, c.theta, kGsMaxIter, kGsTol)) << "GS não convergiu";
        it = cache.emplace(key, U).first;
    }
    return it->second;
}

template <typename F>
void forEachSample(F f) {
    for (int j = 5; j < kMapSize; j += 10) {
        for (int i = 5; i < kMapSize; i += 10) {
            f(j, i);
        }
    }
}

}  // namespace

class SolverTest : public ::testing::TestWithParam<std::tuple<int, Config>> {
protected:
    void SetUp() override {
        map_number = std::get<0>(GetParam());
        config = std::get<1>(GetParam());
        map = loadMap(map_number);
        ASSERT_EQ(map.rows(), kMapSize);
        ASSERT_EQ(map.cols(), kMapSize);
    }

    // Campo definido pela equação: independe de valores gravados
    void expectSolvesEquation(const Eigen::MatrixXd& U) {
        Eigen::MatrixXi is_goal = Eigen::MatrixXi::Zero(map.rows(), map.cols());
        for (const auto& [x, y] : kGoals) {
            is_goal(y, x) = 1;
        }
        auto u = [&](int j, int i) {
            const bool inside = j >= 0 && j < U.rows() && i >= 0 && i < U.cols();
            return inside ? U(j, i) : 0.0;  // fora do mapa é contorno
        };
        const double vx = std::cos(config.theta);
        const double vy = std::sin(config.theta);

        int failures = 0;
        for (int j = 0; j < map.rows(); ++j) {
            for (int i = 0; i < map.cols(); ++i) {
                double expected = 0.0;
                if (map(j, i) == 1 && is_goal(j, i)) {
                    expected = -1.0;
                } else if (map(j, i) == 1) {
                    expected = config.k * ((0.25 + vy * config.ep / 8) * u(j + 1, i) +
                                           (0.25 - vy * config.ep / 8) * u(j - 1, i) +
                                           (0.25 + vx * config.ep / 8) * u(j, i + 1) +
                                           (0.25 - vx * config.ep / 8) * u(j, i - 1));
                }
                if (!(std::abs(U(j, i) - expected) <= kRelTol * std::abs(expected))) {
                    if (failures++ < 5) {
                        ADD_FAILURE() << "j=" << j << " i=" << i << " U=" << U(j, i) << " esperado=" << expected;
                    }
                }
            }
        }
        EXPECT_EQ(failures, 0);
    }

    void expectMatchesReference(const Eigen::MatrixXd& U) {
        std::ifstream file(kReferencePath);
        ASSERT_TRUE(file.is_open()) << kReferencePath;
        int n, j, i, count = 0;
        std::string name;
        double value;
        while (file >> n >> name >> j >> i >> value) {
            if (n != map_number || name != config.name) {
                continue;
            }
            ++count;
            EXPECT_LE(std::abs(U(j, i) - value), kRelTol * std::abs(value)) << "j=" << j << " i=" << i;
        }
        EXPECT_EQ(count, 100);
    }

    // Nos nós da grade a interpolação deve devolver a diferença central
    void expectGradient(const Eigen::MatrixXd& U) {
        for (int j = 2; j < U.rows() - 2; j += 3) {
            for (int i = 2; i < U.cols() - 2; i += 3) {
                const auto g = bilinearGradient(U, i, j);
                EXPECT_DOUBLE_EQ(g[0], -(U(j, i + 1) - U(j, i - 1)) * 0.5);
                EXPECT_DOUBLE_EQ(g[1], -(U(j + 1, i) - U(j - 1, i)) * 0.5);
                // No centro da célula, a média dos quatro nós
                const auto c = bilinearGradient(U, i + 0.5, j + 0.5);
                double gx = 0.0, gy = 0.0, scale = 0.0;
                for (int b = 0; b < 2; ++b) {
                    for (int a = 0; a < 2; ++a) {
                        const auto n = bilinearGradient(U, i + a, j + b);
                        gx += 0.25 * n[0];
                        gy += 0.25 * n[1];
                        scale += std::abs(n[0]) + std::abs(n[1]);
                    }
                }
                EXPECT_LE(std::abs(c[0] - gx), 1e-12 * scale);
                EXPECT_LE(std::abs(c[1] - gy), 1e-12 * scale);
            }
        }
        for (const auto& [x, y] : Cells{{-5, 50}, {50, -5}, {kMapSize + 5, 50}, {50, kMapSize + 5}}) {
            const auto g = bilinearGradient(U, x, y);  // fora do mapa
            EXPECT_EQ(g[0], 0.0);
            EXPECT_EQ(g[1], 0.0);
        }
    }

    int map_number = 0;
    Config config{};
    Eigen::MatrixXi map;
};

TEST_P(SolverTest, OneShotResolveEquacao) { expectSolvesEquation(solveOneShot(map_number, config)); }
TEST_P(SolverTest, GaussSeidelResolveEquacao) { expectSolvesEquation(solveGaussSeidel(map_number, config)); }

TEST_P(SolverTest, OneShotIgualReferencia) { expectMatchesReference(solveOneShot(map_number, config)); }
TEST_P(SolverTest, GaussSeidelIgualReferencia) { expectMatchesReference(solveGaussSeidel(map_number, config)); }

TEST_P(SolverTest, OneShotGradiente) { expectGradient(solveOneShot(map_number, config)); }
TEST_P(SolverTest, GaussSeidelGradiente) { expectGradient(solveGaussSeidel(map_number, config)); }

TEST_P(SolverTest, GaussSeidelIgualOneShot) {
    const Eigen::MatrixXd one_shot = solveOneShot(map_number, config);
    const Eigen::MatrixXd gs = solveGaussSeidel(map_number, config);
    int failures = 0;
    for (int j = 0; j < map.rows(); ++j) {
        for (int i = 0; i < map.cols(); ++i) {
            if (!(std::abs(gs(j, i) - one_shot(j, i)) <= kRelTol * std::abs(one_shot(j, i)))) {
                ++failures;
            }
        }
    }
    EXPECT_EQ(failures, 0) << "células com diferença relativa acima de " << kRelTol;
}

INSTANTIATE_TEST_SUITE_P(
    Mapas, SolverTest, ::testing::Combine(::testing::Values(1, 2, 3), ::testing::ValuesIn(kConfigs)),
    [](const auto& info) {
        return "map" + std::to_string(std::get<0>(info.param)) + "_" + std::get<1>(info.param).name;
    });

// Não depende do solver: só do mapa, da pose e dos destinos
class ReachabilityTest : public ::testing::TestWithParam<int> {};

TEST_P(ReachabilityTest, DestinoLivreEhAlcancavel) {
    EXPECT_TRUE(hasReachableDestinationFromPose(loadMap(GetParam()), kGoals, 3.0, 3.0));
}

TEST_P(ReachabilityTest, DestinoEmObstaculoNaoEhAlcancavel) {
    const Eigen::MatrixXi map = loadMap(GetParam());
    const Cells goal = {{46, 5}};
    ASSERT_EQ(map(goal[0].second, goal[0].first), 0);
    EXPECT_FALSE(hasReachableDestinationFromPose(map, goal, 3.0, 3.0));
}

TEST_P(ReachabilityTest, SemDestinos) {
    EXPECT_FALSE(hasReachableDestinationFromPose(loadMap(GetParam()), {}, 3.0, 3.0));
}

INSTANTIATE_TEST_SUITE_P(Mapas, ReachabilityTest, ::testing::Values(1, 2, 3));

TEST(Referencia, DISABLED_GerarReferencia) {
    std::ofstream file(kReferencePath);
    ASSERT_TRUE(file.is_open()) << kReferencePath;
    file << std::setprecision(17);
    for (int n : {1, 2, 3}) {
        for (const Config& c : kConfigs) {
            const Eigen::MatrixXd U = solveOneShot(n, c);
            forEachSample([&](int j, int i) {
                file << n << " " << c.name << " " << j << " " << i << " " << U(j, i) << "\n";
            });
        }
    }
}

// alignField: warm start of Gauss-Seidel after the map origin moves
namespace {
const double kRes = 0.2;

Eigen::MatrixXd numberedField(int rows, int cols) {
    Eigen::MatrixXd U(rows, cols);
    for (int j = 0; j < rows; ++j) {
        for (int i = 0; i < cols; ++i) {
            U(j, i) = -(1.0 + 10 * j + i);  // distinct non-zero values
        }
    }
    return U;
}
}  // namespace

TEST(AlinharCampo, MesmaOrigemCopiaDireto) {
    const Eigen::MatrixXd U = numberedField(3, 4);
    EXPECT_TRUE(alignField(U, {1.0, 2.0}, {1.0, 2.0}, kRes, 3, 4).isApprox(U, 0.0));
}

TEST(AlinharCampo, MapaCresceParaTrasDeslocaOCampo) {
    // Origin moves 2 cells in -x and 1 in -y: old (j, i) goes to new (j + 1, i + 2)
    const Eigen::MatrixXd U = numberedField(3, 4);
    const Eigen::MatrixXd A = alignField(U, {0.0, 0.0}, {-2 * kRes, -1 * kRes}, kRes, 4, 6);
    ASSERT_EQ(A.rows(), 4);
    ASSERT_EQ(A.cols(), 6);
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 6; ++i) {
            const bool from_old = j >= 1 && i >= 2;
            EXPECT_EQ(A(j, i), from_old ? U(j - 1, i - 2) : 0.0) << "j=" << j << " i=" << i;
        }
    }
}

TEST(AlinharCampo, OrigemAvancaDescartaOQueSaiu) {
    // Origin moves 1 cell in +x: old (j, i) goes to new (j, i - 1); old column 0 is dropped
    const Eigen::MatrixXd U = numberedField(3, 4);
    const Eigen::MatrixXd A = alignField(U, {0.0, 0.0}, {kRes, 0.0}, kRes, 3, 4);
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 4; ++i) {
            EXPECT_EQ(A(j, i), i < 3 ? U(j, i + 1) : 0.0) << "j=" << j << " i=" << i;
        }
    }
}

TEST(AlinharCampo, FracaoDeCelulaArredonda) {
    const Eigen::MatrixXd U = numberedField(3, 4);
    // 0.3 cell: no shift; 0.7 cell: one cell
    EXPECT_TRUE(alignField(U, {0.0, 0.0}, {-0.3 * kRes, 0.0}, kRes, 3, 4).isApprox(U, 0.0));
    const Eigen::MatrixXd A = alignField(U, {0.0, 0.0}, {-0.7 * kRes, 0.0}, kRes, 3, 5);
    EXPECT_EQ(A(0, 1), U(0, 0));
    EXPECT_EQ(A(0, 0), 0.0);
}

TEST(AlinharCampo, SemSobreposicaoDaZeros) {
    const Eigen::MatrixXd U = numberedField(3, 4);
    EXPECT_TRUE(alignField(U, {0.0, 0.0}, {10.0, 10.0}, kRes, 3, 4).isZero(0.0));
}

// worldToGridIndex: cell centers at integer indices (OccupancyGrid convention)
TEST(IndiceDaGrade, CentroDaCelulaDaIndiceInteiro) {
    const double origin = -1.3, res = 0.2;
    for (int i = 0; i < 20; ++i) {
        EXPECT_NEAR(worldToGridIndex(origin + (i + 0.5) * res, origin, res), i, 1e-12);
    }
}

TEST(IndiceDaGrade, ArredondarDaACelulaQueContemOPonto) {
    const double origin = -1.3, res = 0.2;
    for (double w = origin + 0.013; w < origin + 4.0; w += 0.037) {
        const int expected = static_cast<int>(std::floor((w - origin) / res));
        EXPECT_EQ(static_cast<int>(std::round(worldToGridIndex(w, origin, res))), expected) << "w=" << w;
    }
}

// Navigation: a goal next to a wall must count as reachable
TEST(Alcancabilidade, DestinoJuntoAParedeNaNavegacao) {
    Eigen::MatrixXi map = Eigen::MatrixXi::Ones(5, 6);
    map.col(5).setZero();               // wall on the right
    const Cells goal = {{4, 2}};        // free cell next to the wall
    EXPECT_FALSE(hasReachableDestinationFromPose(map, goal, 0.0, 2.0));         // exploration rule
    EXPECT_TRUE(hasReachableDestinationFromPose(map, goal, 0.0, 2.0, false));   // navigation
}
