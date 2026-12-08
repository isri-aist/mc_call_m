# mc_call_m

[mc_rtc] robot module for **CALL-M**, a UR5e arm mounted on a TriOrb omnidirectional base.

The module is built at load time by connecting the `UR5e` module ([mc_ur5e]) to the `TriOrb` module ([mc_triorb])
with `mc_rbdyn::RobotModule::connect`.

- TriOrb's names are unchanged (`base_x`, `base_y`, `base_yaw`, `base`, ...).
- Every UR5e name carries the prefix `ur5e_` (`ur5e_shoulder_pan_joint`, `ur5e_tool0`, `ur5e_base`, ...).

The robot is fixed-base: the base moves through its planar joints `base_x`, `base_y`, `base_yaw`, which come first in
the joint order, followed by the six `ur5e_` joints.

## Mounting

The arm's root (`world`, i.e. `base_link`) is attached by a fixed joint, with an identity transform, to the TriOrb's
`mount` link. That link, from the TriOrb URDF, is fixed on the chassis link `base`, on its top face and yawed by -90
degrees, as the arm is mounted on the real CALL-M.

## Dependencies

- [mc_rtc]
- [mc_triorb]
- [mc_ur5e]

mc_triorb and mc_ur5e must be installed in the same prefix as mc_rtc: configure fails if the `triorb` or `ur5e` module
library is missing there.

## Build & Install

```sh
git clone https://github.com/isri-aist/mc_call_m.git
cd mc_call_m
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
make
sudo make install
cd ..
```

In the mc-rtc-superbuild layout, install next to mc_rtc instead of using `sudo`:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX=/home/vscode/workspace/install -DBUILD_TESTING=ON
cmake --build build
cmake --install build
```

To check that the module builds correctly:

```sh
ctest --test-dir build --output-on-failure
```

The test loads `CallM` from the build tree through `RobotLoader` and checks the robot's name, joint order, name
prefixes, mounting transform and self-collisions.

## Usage

Select the module in your controller configuration:

```yaml
MainRobot: CallM
```

or load it from code:

```cpp
auto rm = mc_rbdyn::RobotLoader::get_robot_module("CallM");
```

## Note: how URI uses it

URI (`isri-aist/uri`) runs CALL-M as one robot, `callm`, with two parts, each its own `uri interface` with its own
driver: `triorb` (`prefix: ""`) and `ur5e` (default prefix `ur5e_`). At startup URI checks that every joint of this
module belongs to exactly one part. It merges the parts' states into the robot's state and splits the robot's command
between them. The prefix `ur5e_` is therefore part of the contract with URI's configuration (see `mc_robots::callm` in
`src/callm.h`).

[mc_rtc]: https://github.com/jrl-umi3218/mc_rtc
[mc_ur5e]: https://github.com/isri-aist/mc_ur5e
[mc_triorb]: https://github.com/isri-aist/mc_triorb
