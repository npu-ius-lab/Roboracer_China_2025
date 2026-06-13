# ROS1 Gazebo Track Environment

This folder contains a Gazebo static world generated from the 2D map image. Black obstacle pixels were converted into solid geometry and extruded to `0.5 m`.

## Outputs

- `models/ros_track_2d_extruded/model.sdf`: Gazebo model definition.
- `models/ros_track_2d_extruded/meshes/obstacles.obj`: 0.5 m obstacle mesh.
- `models/ros_track_2d_extruded/meshes/floor.obj`: ground plane mesh.
- `worlds/ros_track.world`: Gazebo world that includes the model.
- `ros_track_map.pgm` and `ros_track_map.yaml`: matching 2D occupancy map.
- `ros_track_2d_extruded.blend`: Blender source file.

## Run With ROS1

From the workspace root:

```bash
export GAZEBO_MODEL_PATH="$PWD/gazebo_track_3d/models:$GAZEBO_MODEL_PATH"
roslaunch gazebo_ros empty_world.launch world_name:="$PWD/gazebo_track_3d/worlds/ros_track.world"
```

Or use the included launch file from the workspace root:

```bash
roslaunch gazebo_track_3d/launch/ros_track_gazebo.launch
```

## Scale

- Map resolution used for the 3D model: `0.04 m/cell`.
- Simulated size: about `20.64 m x 21.60 m`.
- Obstacle height: `0.5 m`.

Adjust `scripts/prepare_gazebo_map.py` if the real venue scale is different.
