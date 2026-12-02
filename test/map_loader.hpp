#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

inline Eigen::MatrixXi load_map_from_image(const std::string& image_path, int scale = 10, double threshold = 0.5) {
    cv::Mat image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        throw std::runtime_error("Nao foi possivel abrir a imagem: " + image_path);
    }

    cv::Mat image_float;
    image.convertTo(image_float, CV_32F);

    double max_value = 0.0;
    cv::minMaxLoc(image_float, nullptr, &max_value);
    if (max_value > 0.0) {
        image_float /= max_value;
    }

    Eigen::MatrixXi map(image.rows, image.cols);
    for (int j = 0; j < image.rows; ++j) {
        for (int i = 0; i < image.cols; ++i) {
            const float value = image_float.at<float>(j, i);
            map(j, i) = value >= threshold ? 1 : 0;
        }
    }

    if (scale <= 1) {
        return map;
    }

    const int new_rows = std::max(1, static_cast<int>(map.rows() / scale));
    const int new_cols = std::max(1, static_cast<int>(map.cols() / scale));
    Eigen::MatrixXi scaled_map(new_rows, new_cols);

    for (int j = 0; j < new_rows; ++j) {
        for (int i = 0; i < new_cols; ++i) {
            const int src_j = j * scale;
            const int src_i = i * scale;
            int sum = 0;
            for (int r = 0; r < scale && src_j + r < map.rows(); ++r) {
                for (int c = 0; c < scale && src_i + c < map.cols(); ++c) {
                    sum += map(src_j + r, src_i + c);
                }
            }
            scaled_map(j, i) = (sum > 0) ? 1 : 0;
        }
    }

    return scaled_map;
}
