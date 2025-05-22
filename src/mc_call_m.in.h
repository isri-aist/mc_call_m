#pragma once

#include <mc_rbdyn/RobotModuleMacros.h>
#include <mc_rtc/logging.h>
#include <mc_rbdyn/RobotModule.h>
#include <mc_robots/api.h>

#include "config.h"

namespace mc_robots
{

struct MC_ROBOTS_DLLAPI CALLMRobotModule : public mc_rbdyn::RobotModule
{
  CALLMRobotModule();
};

} // namespace mc_robots

extern "C"
{
  ROBOT_MODULE_API void MC_RTC_ROBOT_MODULE(std::vector<std::string> & names)
  {
    names = {"@ROBOT_NAME@"};
  }
  ROBOT_MODULE_API void destroy(mc_rbdyn::RobotModule * ptr)
  {
    delete ptr;
  }
  ROBOT_MODULE_API mc_rbdyn::RobotModule * create(const std::string & n)
  {
    ROBOT_MODULE_CHECK_VERSION("@ROBOT_NAME@")
    if(n == "@ROBOT_NAME@")
    {
      return new mc_robots::CALLMRobotModule();
    }
    else
    {
      mc_rtc::log::error("@ROBOT_NAME@ module cannot create an object of type {}", n);
      return nullptr;
    }
  }
}
