# Dynamic Direct LiDAR Odometry (DDLO, IROS 2024) - headless replication image.
#
# Build (repository root):
#   docker build -t ddlo:demo .
#
# Data: small_town_simulation of the DOALS dataset (1.7 GB zip, CC BY 4.0, no account):
#   bash docker/fetch_data.sh <data>
#
# Demo: the complete sequence, scan by scan, with the IoU / precision / recall of Sec. IV-C:
#   docker run --rm -v <data>:/data:ro -v <out>:/out ddlo:demo
#   (<out> must be writable by the container user; add --user "$(id -u):$(id -g)")
# Options: -e THRESHOLDS="0.3 0.1"  residuum thresholds to run (default 0.3).
#              0.3 gives the numbers of Sec. IV-C (see Fig. 5), 0.1 is the value in DOALS.yaml
#          -e BASELINE=1            also run plain DLO (dynamicDetection: false)
#          -e LAYOUTS="clockwise recorded"  point orders sent to the node, one run each (docker/feed_scans.py)
#          -e OMP_NUM_THREADS=2     OpenMP threads of the authors' nodes
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      python3-numpy \
      ros-noetic-cv-bridge \
      ros-noetic-geometry-msgs \
      ros-noetic-image-transport \
      ros-noetic-jsk-recognition-msgs \
      ros-noetic-nav-msgs \
      ros-noetic-octomap-ros \
      ros-noetic-pcl-ros \
      ros-noetic-tf2-geometry-msgs \
      ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY dynamic_direct_lidar_odometry_msgs src/dynamic_direct_lidar_odometry_msgs
COPY dynamic_direct_lidar_odometry src/dynamic_direct_lidar_odometry
# Upstream documents "catkin build", which finishes the message package first. In a merged
# catkin_make workspace five libraries lack that dependency, so build the messages before.
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -j2 -DCATKIN_ENABLE_TESTING=OFF dynamic_direct_lidar_odometry_msgs_generate_messages \
    && catkin_make -j2 -DCATKIN_ENABLE_TESTING=OFF

COPY docker /demo
RUN useradd --create-home demo && mkdir -p /data /out && chown demo /out
ENV OMP_NUM_THREADS=2 HOME=/tmp ROS_LOG_DIR=/tmp/roslog ROSCONSOLE_STDOUT_LINE_BUFFERED=1
USER demo
CMD ["bash", "/demo/run_demo.sh"]
