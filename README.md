# Final Project ~ Nalin Verma, Andrew Hine, Andrew Johnson, Giovanni Leone

## Slide Deck Link 
[https://northeastern-my.sharepoint.com/:p:/r/personal/leone_gio_northeastern_edu/Documents/Final%20Presentation%20-%20LeGOLOAM.pptx?d=w4f3c3e4f91d94b4495c1f07abef5a542&csf=1&web=1&e=50Oweb]

## Google Drive with Datasets/Screenshots
[https://drive.google.com/drive/folders/1Kq7GKIwrvAKOxP_Tiu7FPgIP1NJqezgO?usp=sharing]

Runs [LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM) (ROS 1 Noetic) in Docker on three datasets:

- **KITTI Odometry seq 00** (Velodyne HDL-64E): `data/kitti00/kitti_00.bag`
- **NUFR-M3F ISEC 4th floor** (Ouster OS-128): `data/nufr/nufr_isec4.bag`
- **Robot lab** (Ouster OS-1-128): `data/robot_lab/robot_lab.bag`

`data/` and all `.bag` files are git-ignored. The bags are lidar-only ROS 1 bags (made with the scripts in `scripts/`).

## Common steps

Allow the container to open RViz on the host display (once per login):

```bash
xhost +local:docker
```

Run everything below from the repo root. Each dataset uses the same three terminals:

1. **Terminal 1**: start the container, then `roslaunch lego_loam run.launch`. This starts LeGO-LOAM and opens RViz.
2. **Terminal 2**: `docker exec -it lego bash`, then start `rosbag record` (before playback).
3. **Terminal 3**: `docker exec -it lego bash`, then `rosbag play`.

`--clock` is required on `rosbag play`, because the launch file sets `use_sim_time`. Stop the recording (Ctrl-C) after `rosbag play` prints `Done.`. `--rm` deletes the container on exit; only the mounted `data/` folder persists.

## KITTI seq 00

Build (the first build takes 15–30 minutes, mostly GTSAM):

```bash
docker build -t lego-loam-kitti docker/kitti_docker
```

Start the container (Terminal 1):

```bash
docker run -it --rm --name lego --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/data":/data -v "$PWD/scripts":/scripts lego-loam-kitti bash
roslaunch lego_loam run.launch
```

Record (Terminal 2), then play (Terminal 3):

```bash
rosbag record -O /data/kitti00/result_kitti00.bag /integrated_to_init /aft_mapped_to_init
```

```bash
rosbag play --clock /data/kitti00/kitti_00.bag
```

After playback, `rosnode kill /mapOptmization` saves the map and the loop-closed keyframe poses (`finalCloud.pcd`, `trajectory_keyframes.tum`, ...) to `/data/`.

## NUFR

Build:

```bash
docker build -t lego-loam-nufr docker/kitti_docker --build-arg N_SCAN=128 \
    --build-arg HORIZON_SCAN=1024 --build-arg ANG_RES_Y=0.331 --build-arg ANG_BOTTOM=20.7 \
    --build-arg GROUND_SCAN_IND=60 --build-arg USE_CLOUD_RING=true
```

Start the container (Terminal 1):

```bash
docker run -it --rm --name lego --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/data":/data -v "$PWD/scripts":/scripts lego-loam-nufr bash
roslaunch lego_loam run.launch
```

Record (Terminal 2), then play (Terminal 3):

```bash
rosbag record -O /data/nufr/result_nufr4.bag /integrated_to_init /aft_mapped_to_init
```

```bash
rosbag play --clock /data/nufr/nufr_isec4.bag
```

## Robot lab

Build:

```bash
docker build -t lego-loam-hunter docker/hunter_docker
```

Start the container (Terminal 1):

```bash
docker run -it --rm --name lego --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/data":/data -v "$PWD/scripts":/scripts lego-loam-hunter bash
roslaunch lego_loam run.launch
```

Record (Terminal 2), then play (Terminal 3):

```bash
rosbag record -O /data/robot_lab/result_robot_lab.bag /integrated_to_init /aft_mapped_to_init
```

```bash
rosbag play --clock -r 0.25 /data/robot_lab/robot_lab.bag /ouster/points:=/velodyne_points
```

The remap is needed because LeGO-LOAM subscribes to `/velodyne_points`. `-r 0.25` keeps the 128-beam clouds from dropping frames.

## Recorded topics

| Topic | Rate | What it is |
|---|---|---|
| `/integrated_to_init` | 10 Hz | Odometry corrected by the latest map pose, one pose per scan |
| `/aft_mapped_to_init` | ~2–5 Hz | Scan-to-map pose with loop closure |

## Credits

- **LeGO-LOAM**: T. Shan and B. Englot, "LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain," IROS 2018. Code: [github.com/RobustFieldAutonomyLab/LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM)
- **KITTI dataset**: A. Geiger, P. Lenz, C. Stiller and R. Urtasun, "Vision meets Robotics: The KITTI Dataset," IJRR 2013. [cvlibs.net/datasets/kitti](https://www.cvlibs.net/datasets/kitti/)
- **NUFR-M3F dataset**: [https://github.com/neufieldrobotics/NUFR-M3F]
