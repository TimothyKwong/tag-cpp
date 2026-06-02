cmake_minimum_required(VERSION 3.22)
project(simulation)

# Enable exporting of all symbols for LLDB
set(LLDB_EXPORT_ALL_SYMBOLS ON)

# Add AddressSanitizer flag for C and C++
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -fsanitize=address -g -O0 ${TORCH_CXX_FLAGS}")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set desired Python version
set(Python3_FIND_STRATEGY LOCATION)
set(Python3_FIND_VERSION 3.12)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)

# Find Box2D
list (APPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/ext/box2d/install/lib/cmake/box2d")
find_package(box2d REQUIRED CONFIG)

# Find Pybind11
list (APPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/ext/pybind11/install/share/cmake/pybind11")
find_package(pybind11 REQUIRED CONFIG)

# Find system-wide Eigen
find_package(Eigen3 3.3 QUIET NO_MODULE)


# Include directories
include_directories(
    include
    ${Python3_INCLUDE_DIRS}
)

# Source files
file(GLOB SOURCES src/*.cpp)

# Build shared modules
add_library(box2d_sim 
    MODULE 
        ${SOURCES}
)

target_link_libraries(box2d_sim 
    PRIVATE 
        pybind11::module 
        box2d::box2d 
        Python3::Python
)

target_include_directories(box2d_sim 
    PRIVATE 
)

if (Eigen3_FOUND)
    message(STATUS "Found system Eigen: ${Eigen3_VERSION}")
    target_link_libraries(box2d_sim PRIVATE Eigen3::Eigen)
else()
    message(WARNING "System Eigen not found, using bundled version.")
    target_include_directories(box2d_sim PRIVATE
        "${CMAKE_SOURCE_DIR}/ext/eigen"
    )
endif()

set_target_properties(box2d_sim 
    PROPERTIES 
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib
        PREFIX "lib"  # remove 'lib' prefix from .so filename
        SUFFIX ".so"  # force .so even on macOS if needed
)
