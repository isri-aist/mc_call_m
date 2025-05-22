#include "mc_call_m.h"

#include <RBDyn/parsers/urdf.h>

#include <filesystem>
namespace fs = std::filesystem;

namespace
{

// This is set by CMake, see CMakeLists.txt
static const std::string ROBOT_DESCRIPTION_PATH = "@DATA_DIR@";

} // namespace

namespace mc_robots
{

CALLMRobotModule::CALLMRobotModule() : mc_rbdyn::RobotModule(ROBOT_DESCRIPTION_PATH, "@ROBOT_NAME@", ROBOT_DESCRIPTION_PATH + "/urdf/CALL_Mmain.urdf")
{
  // True if the robot has a fixed base, false otherwise
  bool fixed = true;

  // Makes all the basic initialization that can be done from an URDF file
  init(rbd::parsers::from_urdf_file(urdf_path, fixed));

  // Automatically load the convex hulls associated to each body
  std::string convexPath = description_paths::convex_DIR;
  fs::path p(convexPath);
  if(fs::exists(p) && fs::is_directory(p))
  {
    std::vector<fs::path> files;
    std::copy(fs::directory_iterator(p), fs::directory_iterator(), std::back_inserter(files));

    for(const auto & b : mb.bodies())
    {
      fs::path ch = p / (b.name() + "_mesh-ch.txt");
      if(fs::exists(ch))
      {
        _convexHull[b.name()] = {b.name(), ch.string()};
      }
    }
  }

  _minimalSelfCollisions = {

    // Arm collision with the base
    {"WRIST_1_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"WRIST_2_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"WRIST_3_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"UPPERARM_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"WRIST_1_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"WRIST_2_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"WRIST_3_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"UPPERARM_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},

    // Gripper collision 
    {"ROBOTIQ_BODY_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "MM_BASE_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_BODY_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "CARGO_LINK", 0.1, 0.05, 0.0},

    // Gripper with arm collision 
    {"ROBOTIQ_BODY_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "WRIST_1_LINK", 0.02, 0.01, 0.0},

    {"ROBOTIQ_BODY_LINK", "WRIST_2_LINK", 0.02, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "WRIST_2_LINK", 0.02, 0.01, 0.0},

    {"ROBOTIQ_BODY_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "UPPERARM_LINK", 0.1, 0.05, 0.0},

    {"ROBOTIQ_BODY_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_LEFT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER1_RIGHT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_LEFT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER2_RIGHT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_LEFT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER3_RIGHT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_LEFT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGER4_RIGHT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_LEFT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0},
    {"ROBOTIQ_FINGERTIP_RIGHT_LINK", "SHOULDER_LINK", 0.1, 0.05, 0.0}
  };

  // Stance: joint name, angle in degrees
  _stance["SHOULDER_PAN"] = {mc_rtc::constants::toRad(0)};
  _stance["SHOULDER_LIFT"] = {mc_rtc::constants::toRad(-40)};
  _stance["ELBOW_JOINT"] = {mc_rtc::constants::toRad(110)};
  _stance["WRIST_1"] = {mc_rtc::constants::toRad(20)};
  _stance["WRIST_2"] = {mc_rtc::constants::toRad(-90)};
  _stance["WRIST_3"] = {mc_rtc::constants::toRad(0)};
}

} // namespace mc_robots
