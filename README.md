# TurtleBot3 Color Tracking

A ROS 1 and Gazebo simulation in which a TurtleBot3 searches for a red target with its camera, drives towards it and stops 1 m in front of it using LiDAR data.

## How it works

```mermaid
flowchart LR
    C[Camera<br/>camera/rgb/image_raw] --> M[HSV red mask]
    M --> G[Target centroid]
    L[LiDAR<br/>scan] --> D[Closest distance ahead]
    G --> K[Motion decision]
    D --> K
    K --> V[cmd_vel]
```

1. **Detection:** Each camera frame is converted from BGR to HSV and thresholded. Red sits at both ends of the hue scale, so two ranges (0-10 and 170-180) are combined.
2. **Centroid:** Image moments give the centre of the red area.
3. **Steering:** The turn rate is proportional to the horizontal distance between the centroid and the image centre, limited to 1 rad/s.
4. **Stopping:** The closest valid LiDAR reading in a window of about 20 degrees ahead is checked.

| Red target visible | Something within 1 m ahead | Behaviour |
|---|---|---|
| No | No | Move forward slowly while turning (search) |
| No | Yes | Turn in place |
| Yes | No | Steer towards the target |
| Yes | Yes | Stop |

## Requirements

- ROS Noetic (Ubuntu 20.04) with Gazebo
- `turtlebot3_description` and `turtlebot3_gazebo`
- `cv_bridge`, OpenCV and NumPy for Python 3

## Run

```bash
cd ~/catkin_ws/src
git clone https://github.com/BaybarsSahinDuran/turtlebot3-color-tracking.git turtlebot3_color_tracking
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash

# Terminal 1: simulation
roslaunch turtlebot3_color_tracking simulasyon.launch

# Terminal 2: tracking node
source ~/catkin_ws/devel/setup.bash
rosrun turtlebot3_color_tracking color_tracking.py
```

The default model is `waffle_pi`, because the `burger` model has no camera.

## Files

| File | Purpose |
|---|---|
| `script/color_tracking.py` | Main node: camera, LiDAR and motion control |
| `script/lazer_verisi.py` | LiDAR only: drive forward and stop at an obstacle |
| `script/nesne_tanima_agirlik_merkezi_bulma.py` | Camera only: contour and centroid detection |
| `script/eskenar_ucgen.py` | Motion only: drive an equilateral triangle |
| `worlds/proje.world` | Walled area with a red box as the target |
| `launch/simulasyon.launch` | Starts the project world with the robot |
| `launch/bos_dunya.launch` | Starts an empty world with the robot |

## Limitations

- The target is found by color only. Any other red object in view would also be followed.
- Obstacles are not avoided on the way to the target; the robot stops in front of them.

## License

MIT
