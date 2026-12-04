#include "callm.h"

#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/RobotModuleMacros.h>
#include <mc_rtc/logging.h>

#include <stdexcept>

namespace mc_robots
{

namespace
{

/** Load a module through RobotLoader, throwing if it is missing. */
mc_rbdyn::RobotModulePtr loadModule(const std::string & name)
{
  auto rm = mc_rbdyn::RobotLoader::get_robot_module(name);
  if(!rm)
  {
    throw std::runtime_error("RobotLoader returned no module for " + name);
  }
  return rm;
}

/** Build the CallM module: the UR5e connected to the TriOrb's mount body. */
mc_rbdyn::RobotModule makeCallM()
{
  auto base = loadModule(callm::BASE_MODULE);
  auto arm = loadModule(callm::ARM_MODULE);
  return base->connect(*arm, callm::MOUNT_BODY, callm::ARM_MOUNT_BODY, callm::ARM_PREFIX,
                       mc_rbdyn::RobotModule::ConnectionParameters{}
                           .name(callm::ROBOT_NAME)
                           .jointType(rbd::Joint::Type::Fixed)
                           .X_this_connection(callm::mountTransform())
                           .X_other_connection(sva::PTransformd::Identity()));
}

/** UR5e links (unprefixed) that can reach the TriOrb chassis. The shoulder link sits on the chassis and is left out,
 * like the UR5e's own base_link pairs leave it out. */
const std::vector<std::string> ARM_LINKS_NEAR_BASE = {"upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link",
                                                      "wrist_3_link"};

} // namespace

CallMRobotModule::CallMRobotModule() : mc_rbdyn::RobotModule(makeCallM())
{
  // connect() keeps each module's own self-collisions (the UR5e's, prefixed) but adds no pair between the two, so the
  // base-vs-arm pairs are appended to each list without duplicating any.
  for(const auto & link : ARM_LINKS_NEAR_BASE)
  {
    const mc_rbdyn::Collision pair{callm::CHASSIS_BODY, callm::ARM_PREFIX + link, 0.01, 0.001, 0.0};
    _minimalSelfCollisions.push_back(pair);
    _commonSelfCollisions.push_back(pair);
  }
}

} // namespace mc_robots

extern "C"
{
  ROBOT_MODULE_API void MC_RTC_ROBOT_MODULE(std::vector<std::string> & names)
  {
    names = {mc_robots::callm::MODULE_NAME};
  }
  ROBOT_MODULE_API void destroy(mc_rbdyn::RobotModule * ptr)
  {
    delete ptr;
  }
  ROBOT_MODULE_API mc_rbdyn::RobotModule * create(const std::string & n)
  {
    ROBOT_MODULE_CHECK_VERSION("CallM")
    if(n == mc_robots::callm::MODULE_NAME)
    {
      try
      {
        return new mc_robots::CallMRobotModule();
      }
      catch(const std::exception & e)
      {
        mc_rtc::log::error("callm module failed to create {}: {}", n, e.what());
        return nullptr;
      }
    }
    mc_rtc::log::error("callm module cannot create an object of type {}", n);
    return nullptr;
  }
}
