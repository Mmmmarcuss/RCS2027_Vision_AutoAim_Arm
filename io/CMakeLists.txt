cmake_minimum_required(VERSION 3.16)

add_subdirectory(serial)
add_library(io STATIC camera.cpp hikrobot/hikrobot.cpp)
if(RM27_OTHER_ROBOTS OR RM27_ROS)
    target_sources(io PRIVATE cboard.cpp)
endif()
if(RM27_ROS)
    target_sources(io PRIVATE usbcamera/usbcamera.cpp)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(sdk_arch arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    set(sdk_arch amd64)
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
target_include_directories(io PUBLIC hikrobot/include)
target_link_directories(io PUBLIC hikrobot/lib/${sdk_arch})
target_link_libraries(io PUBLIC MvCameraControl usb-1.0 yaml-cpp serial)
if(RM27_MINDVISION)
    target_sources(io PRIVATE mindvision/mindvision.cpp)
    target_compile_definitions(io PRIVATE RM27_MINDVISION)
    target_include_directories(io PUBLIC mindvision/include)
    target_link_directories(io PUBLIC mindvision/lib/${sdk_arch})
    target_link_libraries(io PUBLIC MVSDK)
endif()

################## 检查 ROS 环境 ##################
if(RM27_ROS)
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(sensor_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)
find_package(dji_referee_protocol QUIET)

# 如果找不到 ROS 环境，则跳过 ROS 相关的部分
if(NOT ament_cmake_FOUND OR NOT rclcpp_FOUND OR NOT std_msgs_FOUND OR NOT sensor_msgs_FOUND OR NOT rosidl_typesupport_cpp_FOUND OR NOT sp_msgs_FOUND OR NOT dji_referee_protocol_FOUND)
    message(WARNING "ROS2 not found, skipping ROS2 specific code.")
else()
    message(STATUS "ROS2 environment found, compiling ROS2-related code.")

    # 添加 ROS2 相关的文件
    target_sources(io PRIVATE ros2/publish2nav.cpp ros2/ros2.cpp ros2/subscribe2nav.cpp)

    # 设置 ROS2 依赖
    include_directories(${std_msgs_INCLUDE_DIRS})
    include_directories(${sensor_msgs_INCLUDE_DIRS})
    ament_target_dependencies(io rclcpp std_msgs sensor_msgs sp_msgs dji_referee_protocol)
endif()

else()
    target_compile_definitions(io PUBLIC RM27_NO_ROS)
endif()
