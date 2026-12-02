# LeGO-LOAM (ROS 1 Noetic) for our payload: Ouster OS-1-128, lidar_mode 1024x10
# Sensor values read from the bag's /ouster/metadata:
#   128 beams, beam_altitude_angles +20.95 (beam 0, top) ... -21.55 (beam 127, bottom)
#   cloud 128 x 1024, 'ring' field is uint16, frame os_lidar
FROM ros:noetic

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    ros-noetic-desktop-full \
    git cmake build-essential libboost-all-dev python3-pip wget unzip \
 && rm -rf /var/lib/apt/lists/*

# GTSAM 4.0.x
RUN git clone --branch 4.0.3 --depth 1 https://github.com/borglab/gtsam.git /opt/gtsam \
 && cd /opt/gtsam && mkdir build && cd build \
 && cmake .. -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
             -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
 && make -j2 install && ldconfig

# LeGO-LOAM + Noetic fixes + OS-1-128 parameters
#   useCloudRing stays true (default): the cloud has a uint16 'ring' field.
#   Ouster numbers ring 0 = TOP beam; LeGO-LOAM expects ring 0 = BOTTOM, so flip rowIdn.
#   ang_res_y / ang_bottom are unused when useCloudRing = true, but set to match the sensor.
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
 && git clone https://github.com/RobustFieldAutonomyLab/LeGO-LOAM.git \
 && cd LeGO-LOAM/LeGO-LOAM \
 && sed -i 's/-std=c++11/-std=c++14/' CMakeLists.txt \
 && sed -i 's#<opencv/cv.h>#<opencv2/opencv.hpp>#' include/utility.h \
 && sed -i 's/N_SCAN = 16;/N_SCAN = 128;/' include/utility.h \
 && sed -i 's/Horizon_SCAN = 1800;/Horizon_SCAN = 1024;/' include/utility.h \
 && sed -i 's/ang_res_x = 0.2;/ang_res_x = 0.3515625;/' include/utility.h \
 && sed -i 's/ang_res_y = 2.0;/ang_res_y = 0.3346;/' include/utility.h \
 && sed -i 's/ang_bottom = 15.0+0.1;/ang_bottom = 21.55+0.1;/' include/utility.h \
 && sed -i 's/groundScanInd = 7;/groundScanInd = 60;/' include/utility.h \
 && sed -i 's/rowIdn = laserCloudInRing->points\[i\].ring;/rowIdn = N_SCAN - 1 - laserCloudInRing->points[i].ring;/' src/imageProjection.cpp \
 && grep -q 'N_SCAN - 1 - laserCloudInRing' src/imageProjection.cpp

# Noetic tf2: remove leading slashes from frame names
RUN cd /catkin_ws/src/LeGO-LOAM/LeGO-LOAM \
 && sed -i -e 's#"/camera_init"#"camera_init"#g' -e 's#"/camera"#"camera"#g' \
           -e 's#"/aft_mapped"#"aft_mapped"#g' -e 's#"/map"#"map"#g' \
           -e 's#"/base_link"#"base_link"#g' src/*.cpp include/*.h \
 && sed -i -e 's# /camera_init# camera_init#g' -e 's# /camera# camera#g' \
           -e 's# /map# map#g' -e 's# /base_link# base_link#g' launch/*.launch \
 && sed -i -e 's#: /camera_init#: camera_init#g' -e 's#: /map#: map#g' launch/*.rviz

ENV DISABLE_ROS1_EOL_WARNINGS=1

RUN /bin/bash -c "source /opt/ros/noetic/setup.bash && cd /catkin_ws && catkin_make -j1"
RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc
WORKDIR /catkin_ws
