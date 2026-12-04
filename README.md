# mc_callm

[mc_rtc] robot module for **CallM**, a UR5e arm mounted on a TriOrb
omnidirectional base.

It registers one module, `CallM`, built at load time by connecting the `UR5e`
module ([mc_ur5e]) to the `TriOrb` module ([mc_triorb]) with
`mc_rbdyn::RobotModule::connect`. The resulting robot is named `callm`:

- the TriOrb's names are unchanged (`base_x`, `base_y`, `base_yaw`, `base`, ...);
- every UR5e name carries the prefix `ur5e_` (`ur5e_shoulder_pan_joint`,
  `ur5e_tool0`, `ur5e_base`, ...).

The arm's root (`world`, i.e. `base_link`) is attached by a fixed joint, with an
identity transform, to the TriOrb's `mount` link. That link, from the TriOrb
URDF, is fixed on the chassis link `base`, on its top face and yawed by -90
degrees, as the arm is mounted on the real CallM; it replaces the placement
the CallM test controller used to set by hand. The robot is fixed-base: the
base moves through its planar joints `base_x`, `base_y`, `base_yaw`, which come
first in the joint order, followed by the six `ur5e_` joints.

Self-collisions: the minimal and common lists keep the pairs the connected
modules bring (the UR5e's own, prefixed), and add to each the TriOrb chassis
link `base` against `ur5e_upper_arm_link`, `ur5e_forearm_link` and
`ur5e_wrist_{1,2,3}_link` (`mount` has no geometry).

## How URI uses it

URI (`isri-aist/uri`) runs CallM as one robot, `callm`, with two parts, each
its own `uri interface` with its own driver: `triorb` (`prefix: ""`) and `ur5e`
(default prefix `ur5e_`). At startup URI checks that every joint of this module
belongs to exactly one part. It merges the parts' states into the robot's state
and splits the robot's command between them. The prefix `ur5e_` is therefore
part of the contract with URI's configuration (see `mc_robots::callm` in
`src/callm.h`).

## Usage

```yaml
MainRobot: CallM
```

## Build

Requires mc_rtc, mc_triorb and mc_ur5e installed in the same prefix (configure
fails if the `triorb` or `ur5e` module library is missing there). In the
mc-rtc-superbuild layout, install next to mc_rtc:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX=/home/vscode/workspace/install -DBUILD_TESTING=ON
cmake --build build
ctest --test-dir build --output-on-failure
cmake --install build
```

The test loads `CallM` from the build tree through `RobotLoader` and checks the
robot's name, joint order, name prefixes and mounting transform.

[mc_rtc]: https://github.com/jrl-umi3218/mc_rtc
[mc_ur5e]: https://github.com/isri-aist/mc_ur5e
[mc_triorb]: https://github.com/isri-aist/mc_triorb
