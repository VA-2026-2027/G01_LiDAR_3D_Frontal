# Imagem Docker — Grupo 01 (Perceção LiDAR 3D Velodyne VLP-16, ROS 2 Jazzy)
# Quando a imagem base dos docentes estiver publicada, basta trocar o BASE_IMAGE:
#   docker compose build --build-arg BASE_IMAGE=<imagem-base-do-repositorio-comum>
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-c"]

# Instala o driver do Velodyne, ferramentas MCAP/Foxglove/RViz2 e dependências Python
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-rviz2 \
        ros-jazzy-velodyne \
        python3-numpy \
        python3-pip \
        python3-pytest \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages --ignore-installed psutil \
    && pip3 install --no-cache-dir --break-system-packages open3d-cpu

# Workspace ROS 2: pacote de perceção do Grupo 01 (va_g01)
WORKDIR /ws
COPY src/ src/
RUN source /opt/ros/jazzy/setup.bash && colcon build

# Entrypoint: carrega o ROS 2 e o workspace antes de qualquer comando
RUN printf '%s\n' '#!/bin/bash' 'set -e' \
        'source /opt/ros/jazzy/setup.bash' 'source /ws/install/setup.bash' 'exec "$@"' \
        > /entrypoint.sh && chmod +x /entrypoint.sh \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo 'source /ws/install/setup.bash' >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
