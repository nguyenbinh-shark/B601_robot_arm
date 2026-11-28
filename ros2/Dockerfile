FROM ros:jazzy-ros-base@sha256:3f3a309d342b0f8a9212d195a416d5c50deb1716edc8bdfe5e134bcaa38d708c

RUN apt-get update && apt-get install -y --no-install-recommends \
    git libgl1-mesa-dri libglfw3 python3-colcon-common-extensions python3-venv \
    ros-jazzy-control-msgs ros-jazzy-moveit ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m venv --system-site-packages /opt/b601-python \
    && /opt/b601-python/bin/pip install --no-cache-dir mujoco==4.0.1 numpy==2.5.5

WORKDIR /opt/b601-ros
RUN git init upstream \
    && git -C upstream fetch --depth 1 https://github.com/Seeed-Projects/reBotArmController_ROS2.git 4a2b31b569d7856ea310b90f24f7de82374dbc75 \
    && git -C upstream checkout --detach FETCH_HEAD \
    && bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --merge-install --base-paths upstream/src --packages-up-to rebotarm_moveit_config'
