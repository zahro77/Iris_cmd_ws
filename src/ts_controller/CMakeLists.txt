cmake_minimum_required(VERSION 3.8)
project(ts_controller)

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
find_package(ament_index_cpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(lqr_controller REQUIRED)   # modèle non linéaire, mixer, paramètres du drone

# Loi de commande TS (sans ROS)
add_library(ts_core STATIC
  src/ts_gains.cpp
  src/ts_controller.cpp
)
target_include_directories(ts_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(ts_core lqr_controller::lqr_core)

add_executable(ts_check src/ts_check.cpp)
target_link_libraries(ts_check ts_core ament_index_cpp::ament_index_cpp)

add_executable(ts_controller_node src/ts_controller_node.cpp)
target_link_libraries(ts_controller_node
  ts_core
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2::tf2
  ament_index_cpp::ament_index_cpp
)

install(TARGETS ts_check ts_controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
