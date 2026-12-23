FROM docker.io/ros:jazzy

ENV SHELL=/bin/bash
ENV DEBIAN_FRONTEND=noninteractive

# Install dependencies
RUN apt-get update && \
  apt-get install -y \
  python3-pip python3-numpy python3-scipy ros-jazzy-rviz2 ros-jazzy-rqt-common-plugins ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-topic-hardware-interface \
  ros-jazzy-vision-msgs libegl1 libgl1-mesa-dri \
  libserial-dev \
  curl build-essential less htop tree nano vim neovim \
  && \
  rm -rf /var/cache/apk/* && \
  apt-get autoremove -y && \
  apt-get clean && \
  rm -rf /var/lib/apt/lists/*

# Pinocchio provides URDF-based FK, Jacobians, and numerical IK. scipy is
# pip-installed alongside so its version matches the pip numpy (the apt scipy
# breaks against it); the calibration fitting tool needs scipy.optimize.
RUN python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed pin scipy \
  && python3 -c "import pinocchio, scipy.optimize; print('Pinocchio + scipy import OK')"

# Install python dependencies
RUN python3 -m pip install --no-cache-dir --break-system-packages \
  pysoem==1.1.12 mujoco opencv-python-headless

# The simulated camera renders without a window
ENV MUJOCO_GL=egl

# Build SOEM from a fixed release so the image stays reproducible
RUN git clone --depth 1 --branch v2.0.1 https://github.com/OpenEtherCATsociety/SOEM.git /opt/SOEM \
  && mkdir -p /opt/SOEM/build && cd /opt/SOEM/build \
  && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX=/usr/local \
  && cmake --build . -- -j$(nproc) \
  && cmake --build . --target install

# Setup environment
RUN \
  printf "echo rosbuild - Build all packages\n" >> ~/.bashrc && \
  printf "echo rossetup - Source ROS local setup variable\n" >> ~/.bashrc && \
  printf "echo rosclean - Delete build, install and log\n" >> ~/.bashrc && \
  printf "alias rossetup='cd /root/ws/ && source ~/ws/install/local_setup.bash && ros2 daemon start'\n" >> ~/.bashrc && \
  printf "alias rosbuild='colcon build --symlink-install'\n" >> ~/.bashrc && \
  printf "alias rosclean='rm -r ~/ws/build/ ~/ws/install/ ~/ws/log/'\n" >> ~/.bashrc && \
  printf "source /opt/ros/jazzy/setup.bash\n" >> ~/.bashrc && \
  printf "PS1='\[\e[32m\]rascl-container\[\e[0m\]:\[\e[34m\]\w\[\e[0m\]$ '\n" >> ~/.bashrc

WORKDIR /root/ws

CMD ["/bin/bash"]
