//
// Created by ZJZ0 on 2024/3/19.
//
//
// Created by ZJZ0 on 2024/3/19.
//


// ROS2 .h

// clang-format off
// C++
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <algorithm>
#include <ranges>
#include <cmath>
// clang-format on

// Bullet Solve
#include "../include/fire_control_package/BulletSolve.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

using namespace BulletSolve;

int main()
{
  auto pkg_path = ament_index_cpp::get_package_share_directory("fire_control_package");
  std::string filepath = pkg_path+"/resources/bulletGenerate.data";
  generate(filepath);
  std::cout<<filepath<<std::endl;
}
