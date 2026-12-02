set(callm_SRC callm.cpp)
set(callm_HDR callm.h)

add_robot(callm ${callm_SRC} ${callm_HDR})
target_include_directories(callm PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
