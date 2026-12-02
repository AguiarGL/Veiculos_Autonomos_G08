ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-lms1xx \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-rviz2 \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

COPY src/processamento.py /ws/processamento.py

CMD ["bash"]
