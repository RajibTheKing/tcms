FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-pip \
        python3-zmq python3-msgpack python3-yaml python3-numpy python3-opencv python3-gi \
        gir1.2-gstreamer-1.0 \
        gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
        gstreamer1.0-plugins-ugly gstreamer1.0-libav \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# The ROS-free SDK first: it changes rarely, so this layer stays cached.
# To force a re-copy/re-install of the SDK, rebuild with:
#   --build-arg SDK_CACHEBUST=<new value>
ARG SDK_CACHEBUST=1
RUN test -n "$SDK_CACHEBUST"
COPY packages/tcms packages/tcms
RUN pip install --no-cache-dir --break-system-packages ./packages/tcms

# To force a re-copy/re-build of the full packages tree, rebuild with:
#   --build-arg PKGS_CACHEBUST=<new value>
ARG PKGS_CACHEBUST=1
RUN test -n "$PKGS_CACHEBUST"
COPY packages packages
RUN . /opt/ros/jazzy/setup.sh && colcon build --base-paths packages

COPY examples examples
COPY docker/entrypoint.sh /usr/local/bin/
RUN sed -i 's/\r$//' /usr/local/bin/entrypoint.sh && chmod +x /usr/local/bin/entrypoint.sh

# Not root: add `--group-add` / device mappings in compose when real hardware needs them.
RUN useradd --system --create-home tcms
USER tcms

ENV TCMS_CONFIG=/ws/install/tcms_core/share/tcms_core/config/tcms.yaml
EXPOSE 5555 5556

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["ros2", "launch", "tcms_core", "tcms.launch.py"]
