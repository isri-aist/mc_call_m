cmake_minimum_required(VERSION 3.22)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME mc_callm)
set(PROJECT_DESCRIPTION "CallM (UR5e on a TriOrb base) robot module for mc_rtc")
set(PROJECT_URL "https://github.com/isri-aist/mc_call_m")

project(
  ${PROJECT_NAME}
  LANGUAGES CXX
  VERSION 1.0.0)
include(CTest)
enable_testing()

find_package(mc_rtc REQUIRED)

# CallM is built at load time from the TriOrb (mc_triorb) and UR5e (mc_ur5e)
# robot modules through mc_rbdyn::RobotLoader. Neither package exports a CMake
# config, so check that their module libraries are installed next to mc_rtc.
foreach(dep_module triorb ur5e)
  string(TOUPPER "${dep_module}" dep_upper)
  find_file(
    MC_CALLM_${dep_upper}_MODULE
    NAMES "${dep_module}${CMAKE_SHARED_MODULE_SUFFIX}"
          "${dep_module}${CMAKE_SHARED_LIBRARY_SUFFIX}"
    PATHS "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}"
    NO_DEFAULT_PATH)
  if(NOT MC_CALLM_${dep_upper}_MODULE)
    message(
      FATAL_ERROR
        "The ${dep_module} robot module was not found in ${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}; install mc_triorb and mc_ur5e first"
    )
  endif()
  message(
    STATUS "Found ${dep_module} robot module: ${MC_CALLM_${dep_upper}_MODULE}")
endforeach()

add_subdirectory(src)

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
  add_subdirectory(tests)
endif()
