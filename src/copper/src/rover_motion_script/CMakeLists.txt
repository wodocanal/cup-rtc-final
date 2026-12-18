cmake_minimum_required(VERSION 3.8)
project(rover_motion_script LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(FILES scripts/field_bounds.py scripts/field_markers.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/rover_motion_script.py scripts/copper_field.py scripts/run_copper_field.sh
        DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY systemd/ DESTINATION share/${PROJECT_NAME}/systemd)

ament_package()
