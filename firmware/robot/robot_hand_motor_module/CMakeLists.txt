cmake_minimum_required(VERSION 3.16)

set(IDF_TARGET esp32c3)
set(EXTRA_COMPONENT_DIRS "../components")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_LIST_DIR}/../components/can_driver/CMakeLists.txt")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

idf_build_set_property(MINIMAL_BUILD ON)
project(robot_hand_motor_module)
