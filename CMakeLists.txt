cmake_minimum_required(VERSION 3.5)
project(assist_optitrack)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)


find_package(Boost COMPONENTS thread REQUIRED)
include_directories(${Boost_INCLUDE_DIR})
include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)


file(GLOB_RECURSE SCENES_FILES
    "scenes/*.flow"
    "scenes/*.flow.view"
    "scenes/*.py"

)


#find_package(ament_cmake REQUIRED)
#find_package(ament_cmake_auto REQUIRED)
find_package(assist_core REQUIRED)


add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} ${SCENES_FILES})
target_link_libraries(${PROJECT_NAME} ${Boost_LIBRARIES} assist_core)


create_package()

