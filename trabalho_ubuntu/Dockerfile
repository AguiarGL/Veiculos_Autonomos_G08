ARG BASE_IMAGE=va/lidar-esquerdo:latest
FROM ${BASE_IMAGE} AS dependencias
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-venv python3-colcon-common-extensions python3-pytest \
    ros-jazzy-rosidl-default-generators ros-jazzy-lms1xx ros-jazzy-rviz2 \
    ros-jazzy-foxglove-bridge ros-jazzy-robot-state-publisher \
    ros-jazzy-rosbag2-storage-mcap ffmpeg xvfb xauth \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH="/opt/venv/bin:${PATH}"
COPY requirements.txt /tmp/lidar-requirements.txt
RUN python -m pip install --no-cache-dir -r /tmp/lidar-requirements.txt

FROM dependencias
WORKDIR /workspace
COPY ros2_ws/src /workspace/ros2_ws/src
RUN source /opt/ros/jazzy/setup.bash && cd ros2_ws && python -m colcon build --event-handlers console_direct+
COPY scripts /workspace/scripts
COPY config /workspace/config
COPY urdf /workspace/urdf
COPY analysis_results.py /workspace/analysis_results.py
COPY tests /workspace/tests
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "lidar_percecao", "percecao.launch.py"]
