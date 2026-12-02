#pragma once

#include <mc_rbdyn/RobotModule.h>
#include <mc_robots/api.h>

#include <SpaceVecAlg/SpaceVecAlg>

namespace mc_robots
{

/** Constants describing how CallM is assembled.
 *
 * They are the contract shared with URI's configuration of CallM (ADR 0006): the robot `callm` has the parts
 * `triorb` (`prefix: ""`) and `ur5e` (default prefix `ur5e_`). Changing the prefix here without changing that
 * configuration makes URI's startup check (every joint belongs to exactly one part) fail.
 */
namespace callm
{

/** Name under which the module is registered with mc_rbdyn::RobotLoader (`MainRobot: CallM`). */
inline constexpr const char * MODULE_NAME = "CallM";

/** Name of the resulting robot (RobotModule::name), matching its `Robots:` entry in URI. */
inline constexpr const char * ROBOT_NAME = "callm";

/** RobotLoader module the robot is built on. Its names are kept unchanged. */
inline constexpr const char * BASE_MODULE = "TriOrb";

/** RobotLoader module connected onto the base. All of its names are prefixed with ARM_PREFIX. */
inline constexpr const char * ARM_MODULE = "UR5e";

/** Prefix applied to every name coming from the UR5e module: joints, bodies, frames, surfaces, force sensors, body
 * sensors, grippers (`ur5e_shoulder_pan_joint`, `ur5e_tool0`). It also removes the clash between the `base` link
 * both modules have.
 */
inline constexpr const char * ARM_PREFIX = "ur5e_";

/** TriOrb body the arm is mounted on: the `mount` link of the TriOrb URDF, fixed on the chassis link `base`, on its
 * top face and yawed by -90 degrees, as the arm is mounted on the real CallM.
 */
inline constexpr const char * MOUNT_BODY = "mount";

/** TriOrb chassis body: the `base` link of the TriOrb URDF, which carries the chassis convex. The self-collision pairs
 * between the base and the arm use this body, not MOUNT_BODY, which has no geometry.
 */
inline constexpr const char * CHASSIS_BODY = "base";

/** UR5e body attached to MOUNT_BODY, named as in the UR5e module (unprefixed): its root body `world`, which
 * coincides with `base_link`.
 */
inline constexpr const char * ARM_MOUNT_BODY = "world";

/** Transform from MOUNT_BODY to the connection joint (RobotModule::ConnectionParameters::X_this_connection).
 *
 * Identity: the `mount` link already carries the arm's placement on the chassis (its height and its -90 degree yaw),
 * so the arm's root coincides with `mount`. The transform on the arm side (X_other_connection) is identity too.
 */
inline sva::PTransformd mountTransform()
{
  return sva::PTransformd::Identity();
}

} // namespace callm

/** Robot module for CallM, a UR5e arm rigidly mounted on a TriOrb omnidirectional base.
 *
 * Built at construction by loading callm::BASE_MODULE and callm::ARM_MODULE through mc_rbdyn::RobotLoader (from
 * mc_triorb and mc_ur5e) and calling RobotModule::connect on the TriOrb module:
 *   - the UR5e's callm::ARM_MOUNT_BODY is attached to the TriOrb's callm::MOUNT_BODY with a fixed joint placed at
 *     callm::mountTransform();
 *   - the TriOrb's names (`base_x`, `base_y`, `base_yaw`, `base`, ...) are unchanged;
 *   - every UR5e name is prefixed with callm::ARM_PREFIX;
 *   - the robot is named callm::ROBOT_NAME.
 *
 * The TriOrb's planar joints come first in the reference joint order, followed by the prefixed UR5e joints. The
 * robot is fixed-base: the base moves through its planar joints, so a controller needs neither a second robot nor a
 * contact between base and arm.
 *
 * \throws std::runtime_error if either module cannot be loaded or the connection fails.
 */
struct MC_ROBOTS_DLLAPI CallMRobotModule : public mc_rbdyn::RobotModule
{
  CallMRobotModule();
};

} // namespace mc_robots
