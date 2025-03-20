cmake_minimum_required(VERSION 3.8)
project(ugv24_firmware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml-cpp REQUIRED)

pkg_check_modules(SERIAL libserial)

ament_python_install_package(${PROJECT_NAME})

add_library(${PROJECT_NAME} SHARED
    src/ugv24_interface.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE
    include
    "${SERIAL_INCLUDE_DIRS}"
)
target_link_libraries(${PROJECT_NAME} 
    "${SERIAL_LDFLAGS}"
    yaml-cpp
    stdc++fs
)
ament_target_dependencies(${PROJECT_NAME}
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    yaml-cpp
)

pluginlib_export_plugin_description_file(hardware_interface ugv24_interface.xml)

install(
    TARGETS ${PROJECT_NAME}
    DESTINATION lib
)

install(
    DIRECTORY include
    DESTINATION lib
)

install(PROGRAMS
    ${PROJECT_NAME}/read_mpu6050.py
    DESTINATION lib/${PROJECT_NAME}
)

install(
    FILES data/lookup_table.yaml
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(
    include
)
ament_export_libraries(
    ${PROJECT_NAME}
)
ament_export_dependencies(
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    yaml-cpp
)
ament_package()
