Runs [LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM) (ROS1) inside a ROS Noetic Docker container on an Ubuntu 24.04 host, and evaluates it against KITTI ground truth


- **KITTI Raw `2011_09_30_drive_0027`** (= KITTI Odometry sequence 07)
- **NUFR-M3F ISEC `4th_floor`** (Ouster OS-128)

Data folders and all `.bag` files are git-ignored. KITTI data cannot be redistributed (And they are gigabytes worth of data), so download it yourself.

## 1. Prerequisites

Install Docker Engine on Ubuntu (official apt repository), then allow running it without `sudo`:

```bash
sudo usermod -aG docker $USER
```

Log out and back in, then check:

```bash
docker run hello-world
```

Give the VM at least 8 GB RAM for the GTSAM build. Bags are large, so plan on 20+ GB of free disk.


## 2. Build the image

```bash
cd docker/kitti
docker build -t lego-loam .
```

The first build takes 15–30 minutes, most of it compiling GTSAM.


## 3. KITTI data

From the KITTI Raw page (Residential category), download for drive `2011_09_30_drive_0027`:

- `2011_09_30_drive_0027_sync.zip` (synced+rectified)
- `2011_09_30_calib.zip`

From the KITTI Odometry page, download `data_odometry_poses.zip` (ground truth). Seq 07 = this drive, frames 0–1100.

Required layout. Ubuntu's archive tool nests each zip in its own folder, so move things to match:

```
kitti/2011_09_30/
    calib_cam_to_cam.txt
    calib_imu_to_velo.txt
    calib_velo_to_cam.txt
    2011_09_30_drive_0027_sync/
        velodyne_points/ ...
```



## 4. Start the container

```bash
xhost +local:docker
```

```bash
docker run -it --rm --name lego --net=host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/kitti":/data -v "$PWD/scripts":/scripts \
  lego-loam bash
```

Run this from the repo root. `--rm` deletes the container on exit. Only the mounted folders persist.

Open more shells in the same container with:

```bash
docker exec -it lego bash
```

Check the sensor settings that were compiled in:

```bash
grep -n -E 'useCloudRing|N_SCAN|ang_res_y|ang_bottom|groundScanInd' \
  /catkin_ws/src/LeGO-LOAM/LeGO-LOAM/include/utility.h
```


## 5. Convert KITTI to a rosbag

```bash
cd /data
kitti2bag -t 2011_09_30 -r 0027 raw_synced .
```

keep only the lidar topic to save disk space:

```bash
rosbag filter kitti_2011_09_30_drive_0027_synced.bag kitti_07_lidar.bag \
  "topic == '/kitti/velo/pointcloud'"
```

## 6. Run LeGO-LOAM

Terminal 1, which also opens RViz:

```bash
roslaunch lego_loam run.launch
```

Terminal 3 (start before playback):

```bash
rosbag record -O /data/result.bag /integrated_to_init /aft_mapped_to_init
```

Terminal 2:

```bash
rosbag play --clock -r 0.5 /data/kitti_07_lidar.bag /kitti/velo/pointcloud:=/velodyne_points
```

- `--clock` is required, because the launch file sets `use_sim_time`.
- The remap is required, because LeGO-LOAM subscribes to `/velodyne_points`.
- `-r 0.5` keeps the VM from dropping frames.
- Don't publish KITTI's IMU. The 10 Hz OXTS data hurts more than it helps.

Stop the recording only after `rosbag play` prints `Done.`. A full run gives about 1104 poses.

Topics:

- `/integrated_to_init`: fused odometry at 10 Hz, one pose per scan. Use this one for evaluation.
- `/aft_mapped_to_init`: mapping output, about 3 Hz.

## Our payload (ROS 2 bag)

The payload was recorded as a ROS 2 bag, and LeGO-LOAM only reads ROS 1 bags. `scripts/ros2_to_ros1_lidar.py` converts it and fixes three things on the way:

| Problem in the raw bag | What the script does |
|---|---|
| ROS 2 format (mcap) | Writes a ROS 1 bag with only `/ouster/points` (BZ2-compressed, about 1.9 GB) |
| Sensor in internal-clock mode: header stamps count from sensor boot (~2000 s) | Shifts all stamps by one constant so they match the recording time |
| Points with no return are NaN, so every cloud has `is_dense = false`. LeGO-LOAM shuts down on that | Sets NaN points to 0,0,0 and `is_dense = true`. LeGO-LOAM drops zero-range points anyway |

The payload Dockerfile also flips the ring order (`rowIdn = N_SCAN - 1 - ring`), because Ouster numbers ring 0 as the top beam and LeGO-LOAM expects ring 0 at the bottom.

**Data.** Copy the ROS 2 bag folder (the one containing `metadata.yaml` and the `.mcap` files) to `data/payload2_20261201_1945_lidar/`.

**Convert (once).** This runs on the host, in a throwaway Python container, so nothing gets installed:

```bash
docker run --rm -v "$PWD":/work -w /work python:3.12-slim sh -c "pip install -q --root-user-action=ignore rosbags==0.11.11 && python scripts/ros2_to_ros1_lidar.py data/payload2_20261201_1945_lidar data/exp_lidar_test.bag"
```

It should end with `done: 955 clouds`. The script refuses to overwrite an existing output. Docker creates files as root, so delete an old one with:

```bash
sudo rm data/exp_lidar_test.bag
```

**Build:**

```bash
docker build -t lego-loam docker/hunter_docker
```

**Start the container** with `<DATA_DIR>` = `"$PWD/data"` and `<IMAGE>` = `lego-loam`. Then check that the payload settings were compiled in. Expect `N_SCAN = 128`, `Horizon_SCAN = 1024`, and then `1`:

```bash
grep -n "N_SCAN = \|Horizon_SCAN = " /catkin_ws/src/LeGO-LOAM/LeGO-LOAM/include/utility.h; grep -c "N_SCAN - 1 - laserCloudInRing" /catkin_ws/src/LeGO-LOAM/LeGO-LOAM/src/imageProjection.cpp
```


**Run.** Start `roslaunch lego_loam run.launch` in Terminal 1. Then run these two commands, each in its own terminal and in this order:

```bash
rosbag record -O /data/result_payload.bag /integrated_to_init /aft_mapped_to_init
```

```bash
rosbag play --clock -r 0.25 /data/exp_lidar_test.bag /ouster/points:=/velodyne_points
```

The 95 s recording takes about 6–7 minutes at this rate.

There is no ground truth, so check the map and trajectory as for NUFR. LeGO-LOAM assumes a level lidar mount, so a tilted or handheld payload can hurt its ground detection.
