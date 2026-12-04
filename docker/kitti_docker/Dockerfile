# LeGO-LOAM on ROS 1 Noetic, arm64-safe (works on the UTM Ubuntu VM).
# One Dockerfile for every dataset: the sensor settings in utility.h come from build args,
# so GTSAM and the ROS install are built once and only LeGO-LOAM recompiles per dataset.
#
#   KITTI (HDL-64E, defaults):  docker build -t lego-loam-kitti .
#   NUFR  (Ouster OS-128):      docker build -t lego-loam-nufr \
#       --build-arg N_SCAN=128 --build-arg HORIZON_SCAN=1024 --build-arg ANG_RES_Y=0.331 \
#       --build-arg ANG_BOTTOM=20.7 --build-arg GROUND_SCAN_IND=60 --build-arg USE_CLOUD_RING=true .
#   Loop closure is OFF by default (as upstream). Ablation: add  --build-arg LOOP_CLOSURE=true  and a different -t name.
FROM ros:noetic

ENV DEBIAN_FRONTEND=noninteractive \
    DISABLE_ROS1_EOL_WARNINGS=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-desktop-full git cmake build-essential libboost-all-dev libtbb-dev \
        python3-pip perl \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.0.3: system Eigen and no -march=native, or LeGO-LOAM crashes at runtime.
# make -j2 so the VM does not run out of memory.
RUN git clone --depth 1 -b 4.0.3 https://github.com/borglab/gtsam.git /opt/gtsam \
    && mkdir /opt/gtsam/build && cd /opt/gtsam/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DGTSAM_USE_SYSTEM_EIGEN=ON \
         -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_BUILD_TESTS=OFF \
         -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
    && make -j2 install && ldconfig && rm -rf /opt/gtsam

# evo inside the image so it survives `docker run --rm`
RUN pip3 install --no-cache-dir evo

# LeGO-LOAM source plus the Noetic fixes that do not depend on the sensor
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
    && git clone --depth 1 https://github.com/RobustFieldAutonomyLab/LeGO-LOAM.git
WORKDIR /catkin_ws/src/LeGO-LOAM/LeGO-LOAM
RUN sed -i 's#opencv/cv.h#opencv2/opencv.hpp#' include/utility.h \
    && sed -i 's/-std=c++11/-std=c++14/' CMakeLists.txt \
    && (grep -q 'c++14' CMakeLists.txt || sed -i '/^project/a set(CMAKE_CXX_STANDARD 14)' CMakeLists.txt) \
    && perl -pi -e 's#/(camera_init|camera|aft_mapped|laser_odom|map|base_link)\b#$1#g' \
         src/*.cpp launch/*.launch launch/*.rviz

# Sensor settings (defaults = KITTI Velodyne HDL-64E). ang_res_x is 360 / HORIZON_SCAN.
ARG N_SCAN=64
ARG HORIZON_SCAN=1800
ARG ANG_RES_Y=0.427
ARG ANG_BOTTOM=24.9
ARG GROUND_SCAN_IND=50
ARG USE_CLOUD_RING=false
ARG LOOP_CLOSURE=false
RUN perl -0pi -e " \
      s/^extern const bool useCloudRing = [^;]+;/extern const bool useCloudRing = ${USE_CLOUD_RING};/m; \
      s/^extern const int N_SCAN = [^;]+;/extern const int N_SCAN = ${N_SCAN};/m; \
      s/^extern const int Horizon_SCAN = [^;]+;/extern const int Horizon_SCAN = ${HORIZON_SCAN};/m; \
      s/^extern const float ang_res_x = [^;]+;/extern const float ang_res_x = 360.0\/${HORIZON_SCAN};/m; \
      s/^extern const float ang_res_y = [^;]+;/extern const float ang_res_y = ${ANG_RES_Y};/m; \
      s/^extern const float ang_bottom = [^;]+;/extern const float ang_bottom = ${ANG_BOTTOM};/m; \
      s/^extern const int groundScanInd = [^;]+;/extern const int groundScanInd = ${GROUND_SCAN_IND};/m; \
      s/^extern const bool loopClosureEnableFlag = [^;]+;/extern const bool loopClosureEnableFlag = ${LOOP_CLOSURE};/m; \
    " include/utility.h \
    && echo '--- utility.h sensor settings ---' \
    && grep -E '^extern const (bool useCloudRing|int N_SCAN|int Horizon_SCAN|float ang_res_x|float ang_res_y|float ang_bottom|int groundScanInd|bool loopClosureEnableFlag) ' include/utility.h \
    && test "$(grep -cE "^extern const (bool useCloudRing = ${USE_CLOUD_RING}|int N_SCAN = ${N_SCAN}|int Horizon_SCAN = ${HORIZON_SCAN}|float ang_res_y = ${ANG_RES_Y}|float ang_bottom = ${ANG_BOTTOM}|int groundScanInd = ${GROUND_SCAN_IND}|bool loopClosureEnableFlag = ${LOOP_CLOSURE});" include/utility.h)" = 7 \
    || (echo 'utility.h was not patched as expected; see the lines above' && exit 1)

WORKDIR /catkin_ws
# cloud_msgs first: it generates cloud_info.h, which LeGO-LOAM's sources include. Built
# together with -j2, the sources can compile before that header exists.
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCATKIN_WHITELIST_PACKAGES=cloud_msgs \
    && catkin_make -DCATKIN_WHITELIST_PACKAGES="" -j2 \
    && echo 'source /catkin_ws/devel/setup.bash' >> /root/.bashrc
