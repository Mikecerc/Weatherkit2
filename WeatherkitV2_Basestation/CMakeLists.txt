cmake_minimum_required(VERSION 3.16)
set(IDF_TARGET esp32p4 CACHE STRING "WeatherKit base station MCU")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(weatherkit_base_station)
