FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp

RUN apt-get -o Acquire::Retries=5 -o Acquire::http::Timeout=30 update && apt-get -o Acquire::Retries=5 -o Acquire::http::Timeout=30 install -y --no-install-recommends \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-slam-toolbox \
      ros-jazzy-ros-gz \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-xacro \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-cv-bridge \
      ros-jazzy-rmw-fastrtps-cpp \
      python3-opencv \
      python3-numpy \
      python3-yaml \
      python3-pytest \
      python3-sklearn \
      python3-joblib \
      python3-colcon-common-extensions \
      python3-pip \
      mesa-utils libegl1 libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages onnxruntime==1.22.0

# Live view for the web viewer (viewer/, Live tab): WebSocket bridge, started only with rosbridge:=true.
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-rosbridge-server \
    && rm -rf /var/lib/apt/lists/*

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc && \
    echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc

WORKDIR /ws
