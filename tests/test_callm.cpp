// callm.h defines the module's extern "C" entry points, whose create() needs CallMRobotModule's constructor, which
// lives in the module library and is not linked here. Give them internal linkage so the unused copies are dropped;
// the module itself is loaded through RobotLoader.
#include <mc_rbdyn/RobotModuleMacros.h>
#undef ROBOT_MODULE_API
#define ROBOT_MODULE_API [[maybe_unused]] static
#include "callm.h"
#undef ROBOT_MODULE_API

#include <mc_control/MCController.h>
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/Robots.h>

#include <gtest/gtest.h>

#include <SpaceVecAlg/SpaceVecAlg>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace
{

namespace callm = mc_robots::callm;

using RobotModulePtr = std::shared_ptr<mc_rbdyn::RobotModule>;

/** Points RobotLoader at the build tree (CallM) and at mc_rtc's install (TriOrb, UR5e). */
class CallMTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    mc_rbdyn::RobotLoader::clear();
    mc_rbdyn::RobotLoader::update_robot_module_path({CALLM_MODULE_DIR, MC_ROBOTS_INSTALL_DIR});
  }

  static RobotModulePtr load(const std::string & name)
  {
    try
    {
      return mc_rbdyn::RobotLoader::get_robot_module(name);
    }
    catch(const std::exception & e)
    {
      ADD_FAILURE() << "RobotLoader could not load " << name << ": " << e.what();
      return nullptr;
    }
  }

  void SetUp() override
  {
    triorb_ = load(callm::BASE_MODULE);
    ur5e_ = load(callm::ARM_MODULE);
    ASSERT_NE(triorb_, nullptr);
    ASSERT_NE(ur5e_, nullptr);
  }

  static std::string prefixed(const std::string & name)
  {
    return std::string(callm::ARM_PREFIX) + name;
  }

  static std::vector<std::string> bodyNames(const mc_rbdyn::RobotModule & rm)
  {
    std::vector<std::string> names;
    for(const auto & b : rm.mb.bodies())
    {
      names.push_back(b.name());
    }
    return names;
  }

  static std::vector<std::string> frameNames(const mc_rbdyn::RobotModule & rm)
  {
    std::vector<std::string> names;
    for(const auto & f : rm.frames())
    {
      names.push_back(f.name);
    }
    return names;
  }

  static bool contains(const std::vector<std::string> & names, const std::string & name)
  {
    return std::find(names.begin(), names.end(), name) != names.end();
  }

  /** Puts every joint of \p robot at zero (identity for free and spherical joints) and runs forward kinematics. */
  static void zeroConfiguration(mc_rbdyn::Robot & robot)
  {
    auto q = robot.mbc().q;
    for(size_t i = 0; i < q.size(); ++i)
    {
      for(auto & v : q[i])
      {
        v = 0.0;
      }
      const auto type = robot.mb().joint(static_cast<int>(i)).type();
      if((type == rbd::Joint::Free || type == rbd::Joint::Spherical) && !q[i].empty())
      {
        q[i][0] = 1.0; // quaternion w
      }
    }
    robot.mbc().q = q;
    robot.forwardKinematics();
  }

  RobotModulePtr triorb_;
  RobotModulePtr ur5e_;
};

TEST_F(CallMTest, LoadsThroughRobotLoader)
{
  EXPECT_TRUE(mc_rbdyn::RobotLoader::has_robot(callm::MODULE_NAME));
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
}

TEST_F(CallMTest, RobotIsNamedCallm)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  EXPECT_EQ(rm->name, callm::ROBOT_NAME);
}

TEST_F(CallMTest, RefJointOrderIsTriOrbThenPrefixedUR5e)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  std::vector<std::string> expected = triorb_->ref_joint_order();
  ASSERT_FALSE(expected.empty());
  ASSERT_FALSE(ur5e_->ref_joint_order().empty());
  for(const auto & j : ur5e_->ref_joint_order())
  {
    expected.push_back(prefixed(j));
  }
  EXPECT_EQ(rm->ref_joint_order(), expected);
}

TEST_F(CallMTest, TriOrbBodiesAndFramesKeepTheirNames)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  const auto bodies = bodyNames(*rm);
  for(const auto & b : bodyNames(*triorb_))
  {
    EXPECT_TRUE(contains(bodies, b)) << "missing TriOrb body " << b;
  }
  const auto frames = frameNames(*rm);
  for(const auto & f : frameNames(*triorb_))
  {
    EXPECT_TRUE(contains(frames, f)) << "missing TriOrb frame " << f;
  }
}

TEST_F(CallMTest, UR5eBodiesFramesAndSensorsArePrefixed)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  const auto bodies = bodyNames(*rm);
  EXPECT_TRUE(contains(bodies, prefixed("tool0")));
  EXPECT_FALSE(contains(bodies, "tool0"));
  for(const auto & b : bodyNames(*ur5e_))
  {
    EXPECT_TRUE(contains(bodies, prefixed(b))) << "missing prefixed UR5e body " << prefixed(b);
  }
  const auto frames = frameNames(*rm);
  for(const auto & f : frameNames(*ur5e_))
  {
    EXPECT_TRUE(contains(frames, prefixed(f))) << "missing prefixed UR5e frame " << prefixed(f);
  }
  for(const auto & fs : ur5e_->forceSensors())
  {
    auto it = std::find_if(rm->forceSensors().begin(), rm->forceSensors().end(),
                           [&](const mc_rbdyn::ForceSensor & s) { return s.name() == prefixed(fs.name()); });
    ASSERT_NE(it, rm->forceSensors().end()) << "missing prefixed UR5e force sensor " << prefixed(fs.name());
    EXPECT_EQ(it->parentBody(), prefixed(fs.parentBody()));
  }
}

TEST_F(CallMTest, ConnectsDespiteBothModulesHavingABaseLink)
{
  ASSERT_TRUE(contains(bodyNames(*triorb_), "base"));
  ASSERT_TRUE(contains(bodyNames(*ur5e_), "base"));
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  const auto bodies = bodyNames(*rm);
  EXPECT_TRUE(contains(bodies, "base"));
  EXPECT_TRUE(contains(bodies, prefixed("base")));
}

TEST_F(CallMTest, ArmRootSitsAtMountTransformFromMountBody)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  auto robots = mc_rbdyn::loadRobot(*rm);
  auto & robot = robots->robot();
  robot.forwardKinematics();
  const auto & X_0_mount = robot.bodyPosW(callm::MOUNT_BODY);
  const auto & X_0_arm = robot.bodyPosW(prefixed(callm::ARM_MOUNT_BODY));
  const sva::PTransformd X_mount_arm = X_0_arm * X_0_mount.inv();
  const sva::PTransformd expected = callm::mountTransform();
  EXPECT_TRUE(X_mount_arm.translation().isApprox(expected.translation(), 1e-9))
      << "translation " << X_mount_arm.translation().transpose() << ", expected " << expected.translation().transpose();
  EXPECT_TRUE(X_mount_arm.rotation().isApprox(expected.rotation(), 1e-9)) << "rotation\n" << X_mount_arm.rotation();
}

// Independent of callm.h's MOUNT_BODY and mountTransform(): the arm's root must coincide with the TriOrb's `mount`
// link, which sits on the chassis link `base` at the offset given by the installed TriOrb module (its URDF's
// base_to_mount joint) and yawed by -90 degrees, as the arm is mounted on the real CallM.
TEST_F(CallMTest, ArmRootCoincidesWithTriOrbMountLinkAtZeroConfiguration)
{
  // Mount placement as the installed TriOrb module defines it, at zero configuration.
  auto triorbRobots = mc_rbdyn::loadRobot(*triorb_);
  auto & triorb = triorbRobots->robot();
  ASSERT_TRUE(triorb.hasBody("base"));
  ASSERT_TRUE(triorb.hasBody("mount")) << "the installed TriOrb module has no `mount` link";
  zeroConfiguration(triorb);
  const sva::PTransformd X_base_mount_triorb = triorb.bodyPosW("mount") * triorb.bodyPosW("base").inv();

  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  auto robots = mc_rbdyn::loadRobot(*rm);
  auto & robot = robots->robot();
  ASSERT_TRUE(robot.hasBody("mount"));
  zeroConfiguration(robot);
  const auto & X_0_base = robot.bodyPosW("base");
  const auto & X_0_mount = robot.bodyPosW("mount");

  for(const std::string armRoot : {"ur5e_world", "ur5e_base_link"})
  {
    SCOPED_TRACE(armRoot);
    ASSERT_TRUE(robot.hasBody(armRoot));
    const auto & X_0_arm = robot.bodyPosW(armRoot);

    // Same pose as the TriOrb mount link.
    const sva::PTransformd X_mount_arm = X_0_arm * X_0_mount.inv();
    EXPECT_TRUE(X_mount_arm.translation().isZero(1e-9)) << "translation " << X_mount_arm.translation().transpose();
    EXPECT_TRUE(X_mount_arm.rotation().isIdentity(1e-9)) << "rotation\n" << X_mount_arm.rotation();

    // Relative to the chassis link: the TriOrb module's mount offset, yawed by -90 degrees.
    const sva::PTransformd X_base_arm = X_0_arm * X_0_base.inv();
    EXPECT_TRUE(X_base_arm.translation().isApprox(X_base_mount_triorb.translation(), 1e-9))
        << "translation " << X_base_arm.translation().transpose() << ", TriOrb base_to_mount "
        << X_base_mount_triorb.translation().transpose();
    const Eigen::Matrix3d yawMinus90 = sva::RotZ(-M_PI / 2);
    EXPECT_TRUE(X_base_arm.rotation().isApprox(yawMinus90, 1e-6)) << "rotation\n" << X_base_arm.rotation();
    EXPECT_TRUE(X_base_mount_triorb.rotation().isApprox(yawMinus90, 1e-6)) << "TriOrb base_to_mount rotation\n"
                                                                           << X_base_mount_triorb.rotation();
  }
}

// Every body named in a self-collision pair must have a convex: mc_solver::CollisionsConstraint looks the pair up by
// convex name, and MCController's constructor adds the minimal self-collisions, so a missing convex makes any
// controller on CallM throw at construction.
TEST_F(CallMTest, EverySelfCollisionBodyHasAConvex)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  auto robots = mc_rbdyn::loadRobot(*rm);
  const auto & robot = robots->robot();
  ASSERT_FALSE(rm->minimalSelfCollisions().empty());
  ASSERT_FALSE(rm->commonSelfCollisions().empty());
  for(const auto * set : {&rm->minimalSelfCollisions(), &rm->commonSelfCollisions()})
  {
    for(const auto & col : *set)
    {
      for(const auto & body : {col.body1, col.body2})
      {
        if(body.find('*') != std::string::npos)
        {
          continue; // wildcard, expanded against the convexes themselves
        }
        EXPECT_TRUE(robot.hasConvex(body)) << "self-collision " << col.body1 << "/" << col.body2 << ": no convex named "
                                           << body << " in robot " << robot.name();
      }
    }
  }
}

// The TriOrb chassis must be protected against the arm's moving links.
TEST_F(CallMTest, ChassisCollidesWithEveryMovingArmLink)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  std::set<std::pair<std::string, std::string>> pairs;
  for(const auto & col : rm->minimalSelfCollisions())
  {
    pairs.insert({col.body1, col.body2});
    pairs.insert({col.body2, col.body1});
  }
  for(const std::string link : {"upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"})
  {
    EXPECT_TRUE(pairs.count({"base", prefixed(link)}))
        << "no minimal self-collision between base and " << prefixed(link);
  }
}

/** Smallest controller on a robot module: MCController's constructor builds the solver and its self-collisions. */
struct MinimalController : public mc_control::MCController
{
  explicit MinimalController(RobotModulePtr rm) : mc_control::MCController(rm, 0.005) {}
};

TEST_F(CallMTest, ControllerConstructsOnCallM)
{
  auto rm = load(callm::MODULE_NAME);
  ASSERT_NE(rm, nullptr);
  std::unique_ptr<MinimalController> ctl;
  try
  {
    ctl = std::make_unique<MinimalController>(rm);
  }
  catch(const std::exception & e)
  {
    FAIL() << "MCController construction on CallM threw: " << e.what();
  }
  ASSERT_NE(ctl, nullptr);
  EXPECT_EQ(ctl->robot().name(), callm::ROBOT_NAME);
}

} // namespace
