cmake_minimum_required(VERSION 3.28.3)
project(laser_motor_calibration)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

# PCL components explicitly required
find_package(PCL REQUIRED COMPONENTS common io search kdtree registration visualization)

add_executable(laser_motor_calibration
    src/laser_motor_calibration.cpp
)

target_include_directories(laser_motor_calibration PRIVATE
    include
    ${PCL_INCLUDE_DIRS}
)

target_compile_definitions(laser_motor_calibration PRIVATE
    ${PCL_DEFINITIONS}
)

target_link_libraries(laser_motor_calibration
    ${PCL_COMMON_LIBRARIES}
    ${PCL_IO_LIBRARIES}
    ${PCL_SEARCH_LIBRARIES}
    ${PCL_KDTREE_LIBRARIES}
    ${PCL_REGISTRATION_LIBRARIES}
    ${PCL_VISUALIZATION_LIBRARIES}
)

ament_target_dependencies(laser_motor_calibration
    rclcpp
    sensor_msgs
    pcl_conversions
    pcl_ros
)

install(TARGETS
    laser_motor_calibration
    DESTINATION lib/${PROJECT_NAME}
)


install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
