cmake_minimum_required(VERSION 3.10)
project(assist_optitrack)

set(CMAKE_CXX_STANDARD 17)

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

find_package(assist_core REQUIRED)
find_package(Sofa.Core REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} ${SCENES_FILES})
target_link_libraries(${PROJECT_NAME}
    assist_core
    Sofa.Core
    Threads::Threads
)


if(WIN32)
    target_link_libraries(${PROJECT_NAME} ws2_32)
endif()

assist_create_plugin(${PROJECT_NAME})

