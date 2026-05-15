ARG ARCH=arm32v7
ARG MAJOR=daffy
ARG BASE_TAG=${MAJOR}-${ARCH}
ARG BASE_IMAGE=dt-ros-commons
FROM duckietown/${BASE_IMAGE}:${BASE_TAG}

# Python dependencies
COPY ./requirements.txt /code/requirements.txt
RUN pip3 install --no-cache-dir -r /code/requirements.txt

# Copy ROS packages
COPY ./packages /code/catkin_ws/src/

# Build workspace
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    catkin build \
      --workspace /code/catkin_ws \
      --cmake-args -DCATKIN_ENABLE_TESTING=0 \
    && echo "Build OK"

# Launchers
COPY ./launchers /launchers
RUN chmod +x /launchers/*.sh

CMD ["/bin/bash", "/launchers/default.sh"]
