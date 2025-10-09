
cmake_minimum_required(VERSION 3.16)

# Point ESP-IDF to the Decawave driver component directory.
# We auto-detect whether your folder name uses '_' or '-'.
set(_DECADRIVER_DIR "${CMAKE_CURRENT_LIST_DIR}/components/dw3000_decadriver_source/platform/esp-idf")
if(NOT EXISTS "${_DECADRIVER_DIR}")
    set(_DECADRIVER_DIR "${CMAKE_CURRENT_LIST_DIR}/components/dw3000-decadriver-source/platform/esp-idf")
endif()

# Add extra component search paths
set(EXTRA_COMPONENT_DIRS
    "${_DECADRIVER_DIR}"                             # decadriver component lives here
    "${CMAKE_CURRENT_LIST_DIR}/components/libdeca"   # your libdeca wrapper
    "${CMAKE_CURRENT_LIST_DIR}/components/web_interface" # web UI component
    "${CMAKE_CURRENT_LIST_DIR}/components/kinematics"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(makerfab_DW3000)
