cmake_minimum_required(VERSION 3.5)
project(ros2_optitrack)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)
set(CMAKE_BUILD_TYPE RelWithDebInfo)

# find dependencies
find_package(Boost COMPONENTS thread REQUIRED)
find_package(Threads REQUIRED)
find_package(ros2_flow_qt REQUIRED)
find_package(ros2_flow_gl REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(ros2_flow REQUIRED)
#find_package(rclcpp REQUIRED)

#set(required_dependencies
#    "rclcpp"
#)
#ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})


include_directories(src/)
include_directories(${Boost_INCLUDE_DIR})
file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)


#add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
#ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})
target_link_libraries(${PROJECT_NAME} ${Boost_LIBRARIES} ros2_flow ros2_flow_qt ros2_flow_gl)


install(TARGETS
        ${PROJECT_NAME}
        DESTINATION lib/${PROJECT_NAME})


#ament_export_dependencies(${required_dependencies})
#ament_auto_package()

create_package()

