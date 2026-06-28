cmake_minimum_required(VERSION 3.5 FATAL_ERROR)

project( dynamics_calibration )

set(CMAKE_BUILD_TYPE "Debug")

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(GNUInstallDirs)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_BINDIR})

find_package(matplotlib_cpp REQUIRED CONFIG)
find_package(Python3 COMPONENTS Interpreter Development NumPy REQUIRED)

aux_source_directory(./src/ DIR_SRC)
add_subdirectory(./third_party/SOEM/)

add_executable(dynamics_calibration "")
target_include_directories(dynamics_calibration  PRIVATE ./include/)
target_sources(dynamics_calibration PRIVATE ${DIR_SRC})
target_link_libraries(dynamics_calibration PRIVATE soem Python3::Python Python3::NumPy)  

