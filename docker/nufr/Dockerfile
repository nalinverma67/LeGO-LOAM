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

# LeGO-LOAM + Noetic fixes + Ouster OS-128 parameters
# Assumes cloud width = 1024. For 2048: Horizon_SCAN = 2048, ang_res_x = 0.17578125
# Keeps useCloudRing = true (default): requires a uint16 'ring' field in the cloud.
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
 && git clone https://github.com/RobustFieldAutonomyLab/LeGO-LOAM.git \
 && cd LeGO-LOAM/LeGO-LOAM \
 && sed -i 's/-std=c++11/-std=c++14/' CMakeLists.txt \
 && sed -i 's#<opencv/cv.h>#<opencv2/opencv.hpp>#' include/utility.h \
 && sed -i 's/N_SCAN = 16;/N_SCAN = 128;/' include/utility.h \
 && sed -i 's/Horizon_SCAN = 1800;/Horizon_SCAN = 1024;/' include/utility.h \
 && sed -i 's/ang_res_x = 0.2;/ang_res_x = 0.3515625;/' include/utility.h \
 && sed -i 's/ang_res_y = 2.0;/ang_res_y = 0.354;/' include/utility.h \
 && sed -i 's/ang_bottom = 15.0+0.1;/ang_bottom = 22.5+0.1;/' include/utility.h \
 && sed -i 's/groundScanInd = 7;/groundScanInd = 60;/' include/utility.h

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
