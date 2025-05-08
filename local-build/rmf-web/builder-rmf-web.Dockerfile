# Using only the packages we need to speed up build and transfer
ARG TAG="latest"
FROM builder-rosdep:$TAG

ARG NETRC

SHELL ["bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN apt update
RUN mkdir -p /opt/rmf/src/rmf
WORKDIR /opt/rmf
RUN echo ${NETRC} > /root/.netrc

# copy rmf messages repos
COPY local-build/rmf/rmf-src/rmf/*_msgs src/rmf

RUN rosdep update --rosdistro $ROS_DISTRO
RUN rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO \
    --skip-keys roscpp  \
    --skip-keys actionlib \
    --skip-keys rviz \
    --skip-keys catkin \
    --skip-keys move_base \
    --skip-keys amcl \
    --skip-keys turtlebot3_navigation \
    --skip-keys turtlebot3_bringup \
    --skip-keys move_base_msgs \
    --skip-keys dwa_local_planner \
    --skip-keys map_server \
    --skip-keys iginition \
    -y

RUN . /opt/ros/$ROS_DISTRO/setup.sh \
  && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN sed -i '$isource "/opt/rmf/install/setup.bash"' /ros_entrypoint.sh

# copy rmf-web source files
COPY local-build/rmf-web/rmf-web-src src

RUN apt-get update && apt-get install -y python3-venv

# needed for canvas, https://www.npmjs.com/package/canvas
RUN apt-get install -y build-essential libcairo2-dev libpango1.0-dev libjpeg-dev libgif-dev librsvg2-dev

# needed for dev
RUN apt-get install -y vim tmux gdb

RUN pip3 install pipenv

RUN curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.37.2/install.sh | bash && \
  . $HOME/.nvm/nvm.sh && \
  nvm install 16

ENV NVM_DIR $HOME/.nvm

ENV PNPM_HOME /root/.local/share/pnpm
ENV PATH "$PNPM_HOME:$PATH"

#RUN curl -fsSL https://get.pnpm.io/install.sh | env PNPM_VERSION=8.6.12 bash - && \
## Switch to raw github version of script as above is misbehaving
RUN curl -fsSL https://raw.githubusercontent.com/pnpm/get.pnpm.io/main/install.sh | env PNPM_VERSION=8.6.12 bash - && \
    pnpm env use --global 16

RUN cd /opt/rmf/src/rmf-web &&  \
  pnpm config set unsafe-perm && \
  pnpm install --no-frozen-lockfile

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
