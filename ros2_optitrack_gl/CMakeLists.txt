cmake_minimum_required(VERSION 3.5)
project(ros2_optitrack_gl)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(ros2_optitrack REQUIRED)
find_package(ros2_sofa REQUIRED)
find_package(ros2_flow_gl REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} ros2_flow_gl ros2_sofa ros2_optitrack)

create_package()
