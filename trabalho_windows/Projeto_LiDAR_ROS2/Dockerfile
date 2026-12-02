ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-venv python3-colcon-common-extensions python3-pytest \
    ros-jazzy-rosidl-default-generators ros-jazzy-visualization-msgs \
    ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs ros-jazzy-tf2-ros \
    ros-jazzy-rosbag2-storage-mcap ros-jazzy-lms1xx ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH="/opt/venv/bin:${PATH}"
COPY requirements.txt /tmp/requirements.txt
RUN python -m pip install --no-cache-dir -r /tmp/requirements.txt
WORKDIR /workspace
COPY ros2_ws/src /workspace/ros2_ws/src
RUN source /opt/ros/jazzy/setup.bash && cd ros2_ws && python -m colcon build --event-handlers console_direct+
COPY scripts /workspace/scripts
COPY config /workspace/config
COPY analysis_results.py /workspace/analysis_results.py
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "run", "lidar_percecao", "percecao"]
