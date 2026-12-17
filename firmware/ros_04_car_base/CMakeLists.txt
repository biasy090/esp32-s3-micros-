cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "$ENV{HOME}/esp32_ros/micro_ros_espidf_component")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ros_04_car_base)
