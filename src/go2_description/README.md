# Official Unitree Go2 description

The URDF and seven DAE meshes in this package are vendored from:

- Repository: `https://github.com/unitreerobotics/unitree_ros`
- Source path: `robots/go2_description`
- Source commit: `aa0f5c68b5aba347bad409e71b6430407da758d7`
- Retrieved: 2026-07-24
- License: BSD-3-Clause; see `LICENSE`

`urdf/go2_description.urdf` and the files under `dae/` are unmodified
copies of the official Unitree assets.

`urdf/go2_description_static.urdf` is the Gazebo manipulation-scene
variant. It adds a model-level
`<gazebo><static>true</static></gazebo>` extension and bakes the 12 leg
joints into a standing pose: hip `0`, thigh `0.8`, calf `-1.6` radians.
Those joints are changed from revolute to fixed only in the static variant
because ROS 2 Humble's `gazebo_ros/spawn_entity.py` has no initial-joint
argument. All official links, inertials, collision geometry, visuals and
mesh URIs remain unchanged.

The upstream package is ROS 1/catkin. This directory supplies only the
minimal ament packaging needed to resolve the official
`package://go2_description/dae/...` mesh URIs under ROS 2 Humble.
