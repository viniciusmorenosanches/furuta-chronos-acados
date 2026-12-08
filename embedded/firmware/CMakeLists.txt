cmake_minimum_required(VERSION 3.16.0)
# TraceKit: git submodule in components/TraceKit (the IDF registers the components of this folder by itself). It
# brings BTP and TinyShell through the IDF Component Manager (fixed tags in its idf_component.yml, downloaded on the
# first build).
#   git submodule update --init embedded/firmware/components/TraceKit
if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/components/TraceKit/CMakeLists.txt)
    message(FATAL_ERROR "components/TraceKit is empty: run  git submodule update --init  at the repository root")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(furuta_esp32s3 VERSION 0.2.0)
