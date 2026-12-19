# Self-Organizing Edge Computing Distribution Framework for Visual SLAM 

Official implementation of the RA-L paper "Self-Organizing Edge Computing Distribution Framework for Visual SLAM".

If you use parts of this work, or otherwise take inspiration from it, please consider citing the thesis:
```
@ARTICLE{11458821,
  author={Kalliola, Jussi and Suomela, Lauri and Moreschini, Sergio and Hästbacka, David},
  journal={IEEE Robotics and Automation Letters}, 
  title={Self-Organizing Edge Computing Distribution Framework for Visual SLAM}, 
  year={2026},
  volume={11},
  number={5},
  pages={6328-6335},
  doi={10.1109/LRA.2026.3679267}
}
```

---


## System requirements

TBD.


## Pull the repository and build docker container

Pull repository
```
git clone https://github.com/JussiKalliola/VSLAM-distribution-framework.git 
```

Build and run docker container

X86_64 architecture
```sh
cd docker


#Build base image (General ROS2 packages and other system dependencies). Not recommended if no changes are needed (changes in `base.Dockerfile`)
./build_base.sh -v amd64 -p linux/amd64 -t dev

#Build and push the ORB-SLAM3 image separately. Rebuild when ORB-SLAM3 sources or its build dependencies change.
./build_orbslam3.sh -v amd64 -p linux/amd64

#Build the ROS2/distributor runtime image from the prebuilt ORB-SLAM3 image.
./build.sh -v amd64 -p linux/amd64 -t dev

#Or run container with x86_64 version and development tag (Pulls the docker image from dockerhub)
#Tracking (Use `test` -tag if running on edge devices so it does not build the system from scratch)
./run.sh -v amd64 -t dev -n tr -m 0 -d /media/xavier/apple/root/dslam/datasets/
#Others (change container name for LC and LM if used)
./run.sh -v amd64 -t dev -n lm 
```


ARM64 architecture
```sh
cd docker

#Build base image (General ROS2 packages and other system dependencies). Not recommended if no changes are needed (changes in `base.Dockerfile`)
./build_base.sh -v arm64 -p linux/arm64 -t dev

#Build and push the ORB-SLAM3 image separately. Rebuild when ORB-SLAM3 sources or its build dependencies change.
./build_orbslam3.sh -v arm64 -p linux/arm64

#Build the ROS2/distributor runtime image from the prebuilt ORB-SLAM3 image.
./build.sh -v arm64 -p linux/arm64 -t dev

#Or run container with arm64 version and development tag (Pulls the docker image from dockerhub)
#Tracking (Use `test` -tag if running on edge devices so it does not build the system from scratch)
./run.sh -v arm64 -t dev -n tr -m 0 -d /media/xavier/apple/root/dslam/datasets/
#Others (change container name for LC and LM if used)
./run.sh -v arm64 -t dev -n lm 
```

Use the same `-v` tag for the ORB-SLAM3 and runtime image builds. If the runtime build fails, rerun `build.sh`; rerun `build_orbslam3.sh` only when ORB-SLAM3 sources or its build dependencies have changed.

In `dev` mode, the container entrypoint still rebuilds ORB-SLAM3 from the mounted source tree at startup. The separate image prevents a failed ROS2/distributor image build from discarding a successful ORB-SLAM3 image build; it does not change that development startup behavior.

## Reinforcement learning prototype

The `rl/` directory contains the DSLAM PPO training and evaluation prototype,
dataset loaders, and a Python binding to the refactored ORB-SLAM3 core. This
is **not yet an offloading implementation**: the action changes a simulated
reward, while tracking, local mapping and loop closing remain local. Worker
availability and network latency are simulated, and the native keyframe queue
observation is zero. Native CPU/RAM measurements are for the whole process,
not individual environments. The native adapter estimates motion from past
SLAM poses; monocular motion has an unknown scale. The mock backend uses zero
motion. Policies trained here should not be treated as deployed
distribution policies. The older `rl/main.py`, `orbslam3_wrapper.py`, and
`orbslam3_lib/orbslam3_rl` are retained as historical prototypes; use
`train.py` and `play.py` for the current pipeline.

The native prototype rejects simulated actions by default. To run it for a
prototype test, set `slam.allow_simulated_actions=true` for training or use
`--allow-simulated-actions` for evaluation.

After building the regular runtime image as above, build an RL image locally
(use `amd64` instead of `arm64` when appropriate):

```sh
docker build -f docker/rl.Dockerfile \
  --build-arg BASE_IMAGE=jussikalliola/nano-ros2-orbslam3:arm64 \
  -t vslam-rl:local .
docker run --rm -it --entrypoint /bin/bash \
  -v "$PWD/rl:/root/rl" \
  -v "$PWD/thirdparty/ORB_SLAM3:/root/ORB_SLAM3-dev" \
  -v "$PWD/datasets:/root/datasets" \
  vslam-rl:local
```

In the container, rebuild the mounted core and then the binding before using
`slam.backend=native`:

```sh
cd /root/ORB_SLAM3-dev && ./build.sh
cd /root/rl && ./orbslam3_lib/build.sh
export SLAM_SYSTEM_ID=TR
python3 -m unittest discover -s tests
python3 train.py wandb_logging=false slam.allow_simulated_actions=true
```

To test local keyframe handoffs with the EuRoC MH_01 bag, run this command in
the container after the build:

```sh
RL_TEST_EUROC_DIR=/root/datasets/EuRoC \
RL_TEST_VOCAB=/root/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt \
RL_TEST_CONFIG=/root/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml \
PYTHONPATH="$PWD/orbslam3_lib/build/orbslam3_env" \
LD_PRELOAD=/usr/local/lib/libpango_python.so \
SLAM_SYSTEM_ID=TR python3 -m unittest -v tests.test_native_local_integration
```

This test checks local handoffs and reset. It does not test remote routing.

To play a EuRoC bag through three DSLAM processes, build the core and ROS 2
packages from this checkout and start a development container. Then run:

```sh
source /root/colcon_ws/install/setup.bash
python3 /root/rl/run_rosbag.py \
  --bag /root/datasets/EuRoC/MH_01 \
  --vocabulary /root/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt \
  --settings /root/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml \
  --dataset EuRoC --output-dir /root/results/rl-playback --episodes 2
```

Use a new output directory for each run. Each episode has worker logs and a
`frames.jsonl` file. Each record contains the image timestamp, tracking state,
tracking time and, when available, the camera pose in the SLAM world frame.
The poses are online estimates, not final optimized trajectories. Monocular
scale is unknown. A `.partial` file indicates an incomplete episode.
The player uses a separate ROS domain and waits for each tracking result.
It sends images at the recorded rate by default. If processing is slower, it
does not send later images in a burst. Use `--playback-rate` to change the rate.
Use an isolated Docker network for a run. A ROS domain ID does not prevent
other nodes on a shared network from using the same domain.
The player stops if a worker status is missing or its instance changes. It
checks each worker again before it completes an episode. Use
`--worker-timeout` to set the status timeout in seconds. A status response
shows that the ROS node responds; it does not prove that its map is current or
that a keyframe was processed.
Active-map reset has an experimental epoch barrier. The origin waits for
remote workers and in-flight operations before it clears the map. Workers
reject stale data and buffer new-epoch data while the gate is closed. The
buffer holds at most 1,024 messages. A full buffer stops the worker.
The tests cover the origin, a held operation, missing acknowledgements, and
repeated resets during EuRoC playback with three workers in one container.
They do not prove safety across containers or with all types of SLAM work in
flight. A worker crash or
replacement during reset requires a new run. Do not rely on this barrier to
protect map data in production. One invalid-reset test run also left the
tracking worker running until the shutdown timeout. Later runs passed; the
cause is not yet known.
The player keeps output as partial if a reset fails or if it cannot match an
incoming KeyFrame to its map ID. RL playback does not simulate worker loss or
fall back to local processing when a target worker is not registered.
Do not use these runs to train or evaluate an offloading policy.
These records are telemetry, not policy samples. The worker routes are fixed;
the player does not train a policy or test adaptive offloading.

To test map delivery and loop-closing processing in the same container:

```sh
RL_TEST_ROS_BAG=/root/datasets/EuRoC/MH_01 \
RL_TEST_VOCAB=/root/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt \
RL_TEST_CONFIG=/root/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml \
python3 -m unittest -v tests.test_rosbag_integration
```

Run this command from `/root/rl` after sourcing the ROS setup file.

To run the reset barrier tests, set `RL_TEST_VOCAB` and `RL_TEST_CONFIG`, then
run `ctest --output-on-failure -R 'reset_epoch_test|reset_commit_timeout_test'`
in `/root/colcon_ws/build/orbslam3`. Each test waits 30 seconds to check a
missing-worker timeout. CTest skips them if the two paths are not set.

The default configuration expects EuRoC ROS2 bags under `/root/datasets/EuRoC`.
Override the dataset and SLAM paths in `rl/config/config.yaml` or on the
command line. To smoke-test the native binding without a dataset, use
`dataset_name=Mock slam.backend=native slam.allow_simulated_actions=true`
with small training parameters.
To smoke-test training without a dataset or native binding:

```sh
python3 train.py dataset_name=Mock slam.backend=mock wandb_logging=false \
  total_timesteps=500 n_envs=2 agent.n_steps=50 agent.batch_size=100
```

For evaluation, `python3 play.py --help` lists checkpoint, normalization,
dataset and backend options. Mock and native backends are selected explicitly;
missing datasets, bindings, or SLAM paths are errors.


##### Build parameters
- `-h`: **Help**. summary of the parameters 
- `-v`: **Version**. Docker image version build for different architectures. E.g., arm64, amd64, ...
- `-p`: **Platforms**. Same as previous. E.g., arm64, amd64, ...
- `-c`: **Use Cache**. Use cache for building the image. Reduces the build time for subsequent builds, but might cause errors.
- `-t`: **Tag**. Target build. Build process differs slightly with development/production, mainly that SLAM and other modules are prebuilt in the image. Faster for edge devices.


##### Run parameters
- `-h`: **Help**. summary of the parameters 
- `-v`: **Version**. Docker image version build for different architectures. E.g., arm64, amd64, ...
- `-t`: **Tag**. Target build. Build process differs slightly with development/production, mainly that SLAM and other modules are prebuilt in the image. Faster for edge devices.
- `-n`: **Container name**. Container name. Defaults to docker container name set automatically. 
- `-d`: **Dataset**. Mount custom dataset path to docker image (e.g., external HDD). Otherwise mounts /datasets from the project directory.
- `-m`: **Display**. DISPLAY env variable. Uses default if not set. If set, then uses localhost:10.0 

## Run experiments

#### EuRoC Monocular

Run the following commands on different devices/containers

Tracking
```sh
export SLAM_SYSTEM_ID=TR
ros2 run orbslam3 mono ~/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt ~/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml ~/results/EuRoC/V1_03/ false KeyFrameTrajectory-tr.txt true true false camera
```

Local mapping
```sh
export SLAM_SYSTEM_ID=LM
ros2 run orbslam3 mono ~/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt ~/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml ~/results/EuRoC/V1_03/ false KeyFrameTrajectory-lm.txt true false false
```

Loop closing
```sh
export SLAM_SYSTEM_ID=LC
ros2 run orbslam3 mono ~/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt ~/colcon_ws/src/orbslam3_ros2/config/monocular/EuRoC.yaml ~/results/EuRoC/V1_03/ false KeyFrameTrajectory-lc.txt true false false
```

##### List of parameters:
1. ORB Vocabulary file path
2. Config file path
3. Results directory path
4. Visualization on/off [BOOLEAN]
5. Results filename 
6. Subscribe to SLAM topics [BOOLEAN]
7. Main system [BOOLEAN]
8. Integrate omnet++ network simulation [BOOLEAN]. Default: false
9. Camera ROS2 topic [STRING]. Default: /camera

```sh
ros2 run orbslam3 mono orb_path[STRING] config_path[STRING] results_dir[STRING] visualization[BOOLEAN] results_filename[STRING] subscribe[BOOLEAN] main_system[BOOLEAN] camera_topic[STRING]
```

## Datasets

#### ROS2 Bag
##### EuRoC dataset:

```sh
#Monocular - MH_01
ros2 bag play ~/datasets/EuRoC/MH_01/ --remap /cam0/image_raw:=/camera

#Monocular - V2_03
ros2 bag play ~/datasets/EuRoC/V1_03/ --remap /cam0/image_raw:=/camera



#Stereo-inertial
ros2 bag play ~/datasets/EuRoC/MH_01/ --remap /cam0/image_raw:=/camera/left /cam1/image_raw:=/camera/right /imu0:=/imu
```

## Evaluate

Activate python virtual environment 
```sh
cd ~/ && source ~/traj_eval/bin/activate
```

Compare estimated trajectory with ground truth visually
```sh
# Full trajectory: Alignment and scaling with GT data (With visualization)
evo_traj tum ~/results/EuRoC/MH_01/monocular/Trajectory-TR.txt --ref ~/datasets/EuRoC/MH_01/gt.txt -p -as

# KeyFrame trajectories: Alignment and scaling with GT data (With visualization)
evo_traj tum ~/results/EuRoC/MH_01/monocular/KeyFrameTrajectory* --ref ~/results/EuRoC/MH_01/monocular/gt.txt -p -as
```

System performance plots
```sh
cd traj_eval/plots

python3 plot_results.py -category EuRoC -datasets V1_03 -devices 0 -plot_slam true
```


Metrics saved to CSV file from all datasets (SLAM, CPU utilization)
```sh
cd traj_eval/plots
python3 calculate_metrics.py -results ~/results/f_nuc_single_EuRoC/ -gt ~/datasets/EuRoC/ -output ~/results/xavier_single_EuRoC_results.csv
```

More information about SLAM metrics from the documentation in [github by Michael Grupp](https://github.com/MichaelGrupp/evo/wiki/evo_traj)

---

[Dockerhub](https://hub.docker.com/repository/docker/jussikalliola/nano-ros2-orbslam3/general)
