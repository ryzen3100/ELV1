cmake_minimum_required(VERSION 3.16)
# The same memory, cache and compiler settings as the player
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../esp32s3_player/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(elv1_prefetch_test)
