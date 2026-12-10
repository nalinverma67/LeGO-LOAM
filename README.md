Runs [LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM) (ROS1) inside a ROS Noetic Docker container on an Ubuntu 24.04 host, on three datasets:

- **KITTI Odometry seq 00** (Raw `2011_10_03_drive_0027`, HDL-64E), evaluated against ground truth
- **NUFR-M3F ISEC 4th floor** (Ouster OS-128)
- **Robot lab** (our Hunter payload, Ouster OS-1-128, ROS 2 bag)

Data folders and all `.bag` / `.pcd` files are git-ignored. KITTI data cannot be redistributed, so download it yourself.

```
docker/kitti_docker/   LeGO-LOAM image for KITTI 00 and NUFR (sensor set by build args)
docker/hunter_docker/  LeGO-LOAM image for the robot lab payload (OS-1-128)
scripts/               bag conversion, evo evaluation, map plotting
results/               plots (KITTI 00 map, robot lab and apartment trajectories)
data/                  bags and outputs (git-ignored): kitti, kitti00, kitti00_rt, nufr, robot_lab
```

## 1. Prerequisites

Install Docker Engine (official apt repository) and allow running it without `sudo`:

```bash
sudo usermod -aG docker $USER
```

Log out and back in, then check with `docker run hello-world`. Give the VM at least 8 GB RAM for the GTSAM build, and plan on 20+ GB of free disk.

The conversion scripts run on the host in a throwaway Python container, so nothing gets installed:

```bash
docker run --rm -v "$PWD":/work -w /work python:3.12-slim sh -c \
  "pip install -q --root-user-action=ignore rosbags numpy && python scripts/<script>.py ..."
```

## 2. Build the images

From the repo root (see the header of `docker/kitti_docker/Dockerfile` for all build args):

```bash
# KITTI seq 00, as in Shan & Englot (IROS 2018) Sec. IV-D
docker build -t lego-loam-kitti docker/kitti_docker

# NUFR (Ouster OS-128)
docker build -t lego-loam-nufr docker/kitti_docker --build-arg N_SCAN=128 \
    --build-arg HORIZON_SCAN=1024 --build-arg ANG_RES_Y=0.331 --build-arg ANG_BOTTOM=20.7 \
    --build-arg GROUND_SCAN_IND=60 --build-arg USE_CLOUD_RING=true

# Robot lab payload (OS-1-128)
docker build -t lego-loam-hunter docker/hunter_docker
```

The first build takes 15–30 minutes, most of it compiling GTSAM.

The KITTI image also patches LeGO-LOAM to save on shutdown (`rosnode kill /mapOptmization`) to `/data/`: `finalCloud.pcd`, `cornerMap.pcd`, `surfaceMap.pcd`, `trajectory.pcd` and `trajectory_keyframes.tum` (loop-closed keyframe poses), plus per-node `timing_<node>.csv` / `_summary.txt`.

## 3. Prepare the bags

**KITTI seq 00.** Download `data_odometry_poses.zip` from the KITTI Odometry page (only `poses/00.txt` is needed). `kitti_to_bag.py` reads the raw drive (folder, zip or the zip's URL; with a URL it fetches only the Velodyne scans) and writes a lidar-only bag on `/velodyne_points` plus the matching ground truth:

```bash
python scripts/kitti_to_bag.py <2011_10_03_drive_0027_sync> data/kitti00/kitti_00.bag --seq 00 \
    --poses data/kitti/data_odometry_poses/dataset/poses/00.txt --gt data/kitti00/gt_00.tum
```

**NUFR.** Join the floor's split bags into one lidar-only bag (ring re-oriented, NaNs dropped):

```bash
python scripts/nufr_lidar.py data/nufr/nufr_isec4.bag <in1.bag> <in2.bag> ...
```

**Robot lab.** The payload was recorded as a ROS 2 bag (mcap). `ros2_to_ros1_lidar.py` converts it and fixes three things:

| Problem in the raw bag | What the script does |
|---|---|
| ROS 2 format (mcap) | Writes a ROS 1 bag with only `/ouster/points` (BZ2-compressed) |
| Sensor in internal-clock mode: header stamps count from sensor boot | Shifts all stamps by one constant so they match the recording time |
| No-return points are NaN, so `is_dense = false` and LeGO-LOAM shuts down | Sets NaN points to 0,0,0 and `is_dense = true` (dropped later by the range filter) |

```bash
python scripts/ros2_to_ros1_lidar.py <ros2_bag_dir> data/robot_lab/robot_lab.bag
```

The hunter image also flips the ring order (`rowIdn = N_SCAN - 1 - ring`), because Ouster numbers ring 0 as the top beam.

## 4. Run LeGO-LOAM

Start the container from the repo root (after `xhost +local:docker`), with the image for the dataset:

```bash
docker run -it --rm --name lego --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/data":/data -v "$PWD/scripts":/scripts lego-loam-kitti bash
```

Open more shells with `docker exec -it lego bash`, then in separate terminals:

```bash
roslaunch lego_loam run.launch
rosbag record -O /data/kitti00/result_kitti00.bag /integrated_to_init /aft_mapped_to_init
rosbag play --clock /data/kitti00/kitti_00.bag
```

- `--clock` is required, because the launch file sets `use_sim_time`.
- For the robot lab bag add the remap `/ouster/points:=/velodyne_points` and slow it down (`-r 0.25`).
- Stop recording after `rosbag play` prints `Done.`, then `rosnode kill /mapOptmization` to save the map.

Topics:

| Topic | Node | Rate | What it is |
|---|---|---|---|
| `/laser_odom_to_init` | featureAssociation | 10 Hz | Scan-to-scan odometry only; drifts |
| `/aft_mapped_to_init` | mapOptimization | ~2–5 Hz | Scan-to-map with loop closure |
| `/integrated_to_init` | transformFusion | 10 Hz | Odometry corrected by the latest map pose, one per scan |

The recorded poses are what LeGO-LOAM published live: a loop closure does not change poses already published. For the loop-closed trajectory, evaluate `trajectory_keyframes.tum` instead.

## 5. Evaluate and plot

KITTI seq 00 with evo (APE and RPE; handles the LeGO-LOAM / KITTI axis difference):

```bash
scripts/eval_kitti.sh data/kitti00/trajectory_keyframes.tum data/kitti00/gt_00.tum data/kitti00/eval_keyframes
scripts/eval_kitti.sh data/kitti00/result_kitti00.bag data/kitti00/gt_00.tum data/kitti00/eval_live
```

Top-down map coloured by elevation (like Fig. 10 of the paper):

```bash
python scripts/plot_kitti_map.py data/kitti00/finalCloud.pcd results/kitti00_map.png --traj data/kitti00/trajectory.pcd
```

NUFR and the robot lab have no ground truth, so check the map and trajectory visually.
