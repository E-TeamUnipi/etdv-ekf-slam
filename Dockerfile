FROM ros:humble

##############################
# Base dependencies
##############################
RUN apt update && apt install -y \
    python3-colcon-common-extensions \
    python3-matplotlib \
    ros-humble-foxglove-bridge \
    libpcl-dev \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    libyaml-cpp-dev \
    nano \
    && rm -rf /var/lib/apt/lists/*

##############################
# Dependencies for CasADi + MPC
##############################
RUN apt update && apt install -y \
    cmake \
    g++ \
    gfortran \
    git \
    wget \
    libblas-dev \
    liblapack-dev \
    pkg-config \
    swig \
    coinor-libipopt-dev \
    libeigen3-dev \
    ros-humble-tf2-ros \
    ros-humble-tf2-eigen \
    ros-humble-geometry-msgs \
    libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*

##############################
# Build and install CasADi from source
##############################
RUN cd /tmp && \
    git clone https://github.com/casadi/casadi.git && \
    cd casadi && \
    mkdir build && cd build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DWITH_IPOPT=ON \
        -DWITH_LAPACK=ON \
        -DWITH_OPENMP=ON \
        -DWITH_THREAD=ON \
        -DCMAKE_INSTALL_PREFIX=/usr/local && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    cd /tmp && rm -rf casadi

##############################
# Verify CasADi Installation
##############################
RUN echo "=== Verifying CasADi installation ===" && \
    ls /usr/local/include/casadi && \
    ls -lh /usr/local/lib/libcasadi* && \
    echo '#include <casadi/casadi.hpp>\nint main(){ casadi::MX x; return 0; }' \
      > /tmp/test_casadi.cpp && \
    g++ /tmp/test_casadi.cpp -I/usr/local/include -L/usr/local/lib -lcasadi -o /tmp/test && \
    /tmp/test && echo "✓ CasADi OK" && rm /tmp/test /tmp/test_casadi.cpp

##############################
# Prepare ROS workspace
##############################
SHELL ["/bin/bash", "-c"]
WORKDIR /ros2_ws

# Copy only the package directories (not Dockerfile, docker-compose, etc)
COPY pacsim/ ./pacsim/
COPY circular_controller/ ./circular_controller/
COPY ekf_slam/ ./ekf_slam/
COPY etdv_pid/ ./etdv_pid
# Se hai altri pacchetti, aggiungili qui:
# COPY altro_pacchetto/ ./altro_pacchetto/

##############################
# Build ALL ROS2 packages (now includes etdv_control)
##############################
RUN echo "=== Building all ROS2 packages ===" && \
    source /opt/ros/humble/setup.bash && \
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

##############################
# Persistent environment
##############################
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc && \
    echo "export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH" >> /root/.bashrc

ENV LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH

CMD ["/bin/bash"]
