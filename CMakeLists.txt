cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME mc_call_m)
set(PROJECT_DESCRIPTION "call-m robot module")
set(PROJECT_URL "")

project(
  ${PROJECT_NAME}
  LANGUAGES CXX
  VERSION 1.0.0)

set(ROBOT_NAME "call_m")

find_package(mc_rtc REQUIRED)

### Install description
import_robot_description("call_m_description")

### Install robot module
add_subdirectory(src)

