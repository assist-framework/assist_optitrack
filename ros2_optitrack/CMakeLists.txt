cmake_minimum_required(VERSION 3.5)
project(ros2_optitrack)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(Boost COMPONENTS thread REQUIRED)
find_package(ros2_flow_qt REQUIRED)
find_package(ros2_flow_gl REQUIRED)
#find_package(Threads REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(ros2_flow REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} ros2_flow ros2_flow_qt ros2_flow_gl)

#create_package()

