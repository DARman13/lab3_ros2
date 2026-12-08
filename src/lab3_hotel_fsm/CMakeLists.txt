cmake_minimum_required(VERSION 3.8)
project(lab3_hotel_fsm)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(smacc2 REQUIRED)
find_package(lab3_interfaces REQUIRED)

add_executable(sm_hotel_cleaning_node src/sm_hotel_cleaning_node.cpp)
target_include_directories(sm_hotel_cleaning_node PRIVATE include)
ament_target_dependencies(sm_hotel_cleaning_node rclcpp rclcpp_action smacc2 lab3_interfaces)

install(TARGETS sm_hotel_cleaning_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
