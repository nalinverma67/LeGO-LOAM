Runs [LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM) (ROS1) inside a ROS Noetic Docker container on an Ubuntu 24.04 host, and evaluates it against KITTI ground truth


- **KITTI Raw `2011_09_30_drive_0027`** (= KITTI Odometry sequence 07): working, evaluated.
- **NUFR-M3F ISEC `4th_floor`** (Ouster OS-128): in progress.

Data folders and all `.bag` files are git-ignored. KITTI data may not be redistributed, so download it yourself.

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

The first build takes 15–30 minutes, most of it compiling GTSAM. Later rebuilds reuse the cache.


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


## 5. Convert KITTI to a rosbag (once)

```bash
cd /data
kitti2bag -t 2011_09_30 -r 0027 raw_synced .
```

Optional: keep only the lidar topic to save disk space:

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
