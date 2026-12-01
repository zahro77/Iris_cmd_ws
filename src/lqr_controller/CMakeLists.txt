cmake_minimum_required(VERSION 3.8)
project(lqr_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# Modèle, solveur LQR et loi de commande (sans ROS)
add_library(lqr_core SHARED
  src/drone_model.cpp
  src/lqr.cpp
  src/lqr_controller.cpp
)
target_include_directories(lqr_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)

# Vérification hors ligne : matrices, pôles, simulation non linéaire
add_executable(lqr_check src/lqr_check.cpp)
target_link_libraries(lqr_check lqr_core)

# Nœud ROS 2
add_executable(lqr_controller_node src/lqr_controller_node.cpp)
target_link_libraries(lqr_controller_node
  lqr_core
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2::tf2
)

install(TARGETS lqr_check lqr_controller_node
  DESTINATION lib/${PROJECT_NAME}
)
# Bibliothèque réutilisée par mpc_controller (même modèle, même représentation d'état)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS lqr_core
  EXPORT export_lqr_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_lqr_core HAS_LIBRARY_TARGET)
ament_export_dependencies(eigen3_cmake_module Eigen3)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
