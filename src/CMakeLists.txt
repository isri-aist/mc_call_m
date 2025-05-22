
configure_file(${PROJECT_NAME}.in.cpp "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.cpp")
configure_file(${PROJECT_NAME}.in.h "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}.h")
configure_file(config.h.in "${CMAKE_CURRENT_BINARY_DIR}/include/config.h")


add_robot(${ROBOT_NAME} "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.cpp")
# [optinal] add linkage and include dependencies here 
target_include_directories(${ROBOT_NAME} PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>)

target_include_directories(${ROBOT_NAME} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")