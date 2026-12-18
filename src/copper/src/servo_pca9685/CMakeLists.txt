cmake_minimum_required(VERSION 3.8)
project(servo_pca9685 LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/servo_pca9685_node
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

ament_package()
