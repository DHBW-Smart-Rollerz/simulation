# ROS2 Simulation Package

[![Build Test](https://github.com/DHBW-Smart-Rollerz/simulation/actions/workflows/build-test.yaml/badge.svg)](https://github.com/DHBW-Smart-Rollerz/simulation/actions/workflows/build-test.yaml)

This package provides a simulation environment for Smarty, built using ROS 2 and Gazebo. It allows you to define custom roads, visualize Smarty's behavior, and test various scenarios.

## Installation
Before installation, ensure you have ROS 2 installed and your [smarty workspace](https://github.com/DHBW-Smart-Rollerz/.dotfiles/wiki/5.-Install-Smarty-Software-Stack) is properly set up.

1. Clone this repository into the `src` directory of your smarty workspace: 
```bash
    cd smarty_workspace/src
    git clone <repository_url>
```
2. Install necessary libraries
```bash
    sudo apt install libcairo2-dev
    make install_python # installs pip dependecies from requirements.txt
```
3. Build the simulation package
```bash
    make build PKG=simulation # remove the 'PKG' argument to build the whole workspace
``` 
4. If the build fails, clean and rebuild the entire workspace 
```bash
    make clean
    make build
``` 
## Usage

### Launch simulation

To launch the simulation environment, execute the following command. This will start Gazebo (the simulator) along with RViz for visualization.
```bash
    ros2 launch simulation simulation.launch.py
``` 
Static and dynamic obstacle counts can be set at startup. Static count is the
total number of non-parking obstacles; authored road obstacles count toward it.
Parking-space boxes are always retained. Dynamic obstacles start at randomized
points on eligible sections by default; set `randomize_dynamic_start:=false` for
seed-repeatable starting positions.
```bash
ros2 launch simulation simulation.launch.py static_obstacle_count:=2 dynamic_obstacle_count:=1 randomize_dynamic_start:=true
```
After that you can start the rest of the smarty software stack if needed. No other commands are needed for mocking the actual car with the simulation. The simulation is a "drop-in" replacement for the actual smarty.

**Run smarty software stack:**
```bash
    ros2 launch camera_preprocessing camera_preprocessing.launch.py
    ros2 launch lane_detection_ai lane_detection_ai.launch.py debug:=true # -> if debug image is desired
    ros2 launch pathplanning pathplanning.launch.py
    ros2 run querregelung querregelung
    ros2 topic pub /control/velocity/target std_msgs/Float32 "{data: 1.0}"
``` 

If the simulation runs slowly, its performance may be limited by Gazebo physics/rendering, camera image transport, visualization, or the rest of the software stack. Measure the relevant processes and real-time factor before attributing the slowdown to host hardware or changing simulation settings.
At the bottom right of the 3D scene you can see a percentage. If you can't see it - it's black text in front of the black road, so move the view a little. This number indicates the percentage of time that passes in the simulation compared to the real world. A low number is bad and you should reach 30% for the simulation to be usable.


For measured startup phases, a camera-bridge comparison, and a proposed investigation order, see the [performance measurement guide](PERFORMANCE.md).
For the pre-branch laptop measurements and hardware configuration, see the
[laptop baseline report](BASELINE_LAPTOP.md).

### Architecture

The [launch file](launch/simulation.launch.py) starts Gazebo, the ROS–Gazebo
bridge, the simulation nodes, and optionally RViz or keyboard control.
`world_spawner` loads the selected [road](models/roads/), renders its surface,
and adds the road, signs, and obstacles to the world. The control bridge turns
velocity and steering commands into `/smarty/cmd_vel`; the sensor bridge
publishes vehicle velocity from Gazebo odometry. Camera and IMU data reach ROS
through `ros_gz_bridge`. The perception and control stack runs separately.

The ROS node topics and road selection are in
[`ros_params.yaml`](config/ros_params.yaml); the Gazebo-to-ROS mappings are in
[`ros_gz_bridge.yaml`](config/ros_gz_bridge.yaml). Check these parameters
instead of assuming the Python fallback topic names are in use.

### Create new road

1. Define new road layouts by creating models within the `models/roads` directory. You can take a look at the default road to get some ideas on how to create a new road.
2. Update the `ros_params.yaml` configuration file located in the `config/` directory to specify the newly created road model you want to use.

### Keyboard control

Basic keyboard control is available for manually driving the Smarty vehicle and can be activated with the `keyboard_control` launch parameter.

```bash
    ros2 launch simulation simulation.launch.py keyboard_control:=true
``` 

* **W / Up Arrow:** Increase forward speed or decrease reverse speed. The vehicle maintains the set speed.
* **S / Down Arrow:** Decrease forward speed or increase reverse speed. The vehicle maintains the set speed.
* **A / Left Arrow:** Steer left.
* **D / Right Arrow:** Steer right.

This provides simple manual driving capabilities. Note that this node publishes commands directly to the vehicle's velocity and steering topics, which **will interfere** with autonomous lateral and longitudinal controllers if they are active simultaneously. Only use one control method at a time.

## Structure

- `config/`: ROS Node parameters, RViz config and Mapping config between ROS and Gazebo
- `launch/`: Launch file to start the simulation
- `models/`: Contains the World and Smarty model together with its meshes as well as the defined roads 
- `resource/`: Contains the package name (required to build with colcon)
- `simulation`: Contains the required nodes to launch and communicate with gazebo
- `test/`: Contains all tests
- `package.xml`: Contains metadata about the package
- `setup.py`: Used for Python package configuration
- `setup.cfg`: Additional configuration for the package
- `requirements.txt`: Python dependencies

## Contributing

Thank you for considering contributing to this repository! Here are a few guidelines to get you started:

1. Fork the repository and clone it locally.
2. Create a new branch for your contribution.
3. Make your changes and ensure they are properly tested.
4. Commit your changes and push them to your forked repository.
5. Submit a pull request with a clear description of your changes.

We appreciate your contributions and look forward to reviewing them!

## License

This repository is licensed under the MIT license. See [LICENSE](LICENSE) for details.
