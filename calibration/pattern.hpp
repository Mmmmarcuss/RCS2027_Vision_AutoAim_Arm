#pragma once
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

inline bool find_pattern(const cv::Mat & img, const YAML::Node & yaml, std::vector<cv::Point2f> & points)
{
  const cv::Size size(yaml["pattern_cols"].as<int>(), yaml["pattern_rows"].as<int>());
  if (yaml["pattern_type"].as<std::string>("circles") == "chessboard")
    return cv::findChessboardCornersSB(img, size, points);
  return cv::findCirclesGrid(img, size, points);
}

inline std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;

  for (int i = 0; i < pattern_size.height; i++)
    for (int j = 0; j < pattern_size.width; j++)
      centers_3d.push_back({j * center_distance, i * center_distance, 0});

  return centers_3d;
}
