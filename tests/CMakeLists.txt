find_package(GTest REQUIRED)

add_executable(test_callm test_callm.cpp)
target_link_libraries(test_callm PRIVATE mc_rtc::mc_rbdyn mc_rtc::mc_control
                                         GTest::gtest_main)
target_include_directories(test_callm PRIVATE "${PROJECT_SOURCE_DIR}/src")
# Load the CallM module from the build tree, TriOrb and UR5e from the mc_rtc
# install.
target_compile_definitions(
  test_callm
  PRIVATE CALLM_MODULE_DIR="$<TARGET_FILE_DIR:callm>"
          MC_ROBOTS_INSTALL_DIR="${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}")
add_dependencies(test_callm callm)
add_test(NAME test_callm COMMAND test_callm)
