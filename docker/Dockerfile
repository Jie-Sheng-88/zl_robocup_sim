# ROS 2 Humble toolchain for building and running zl_robocup_sim on any Linux host (driven by docker/sim.sh).
#
# The source trees (this repo, the brain workspaces) are bind-mounted at run time, not copied in: they build in
# place inside the container, so their install/ trees carry container paths. The image only holds the toolchain
# and libraries. The zl_robot runtime is never part of the image; it is bind-mounted read-only (see sim.sh).
FROM ros:humble-ros-base-jammy

ARG UID=1000
ARG GID=1000
ARG ORT_VERSION=1.23.2
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git sudo python3-pip python3-yaml python3-numpy python3-scipy \
      python3-colcon-common-extensions \
      ros-humble-rmw-cyclonedds-cpp ros-humble-domain-bridge ros-humble-eigen3-cmake-module \
      ros-humble-cv-bridge ros-humble-behaviortree-cpp ros-humble-backward-ros ros-humble-image-transport \
      ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-diagnostic-msgs ros-humble-visualization-msgs \
      ros-humble-nav-msgs ros-humble-std-srvs ros-humble-launch-ros ros-humble-rosidl-default-generators \
      ros-humble-rosidl-default-runtime \
      libeigen3-dev libyaml-cpp-dev libopencv-dev libpcl-dev libboost-all-dev \
      libgl1-mesa-dev libglu1-mesa-dev libegl1 libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev \
      libxi-dev libxxf86vm-dev mesa-utils \
      iproute2 procps psmisc less curl ca-certificates ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# zl_robot 1.2.26 needs numpy<2 (apt cv_bridge is built against NumPy 1.x) and onnxruntime for its policies.
RUN python3 -m pip install --no-cache-dir "numpy>=1.24,<2" "onnxruntime>=1.18,<1.24" pynacl "rerun-sdk==0.20.3"

# ONNX Runtime C++ (headers + libs) for brain packages that link it (e.g. a vision package): Microsoft's official
# Microsoft.ML.OnnxRuntime package on nuget.org, which carries the same headers and linux-x64 libraries as the
# release tarball. Installed to /usr/local the way the tarball would be (libonnxruntime.so -> .so.1 -> .so.VERSION).
# Pinned by checksum; to use another version, pass both ORT_VERSION and ORT_SHA256.
ARG ORT_SHA256=25fe172f7fcdf34f2b5b02c8b997f6b88abc282956849d4af4335af23d0c4e4a
RUN curl -fsSL -o /tmp/ort.nupkg "https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime/${ORT_VERSION}" \
    && echo "${ORT_SHA256}  /tmp/ort.nupkg" | sha256sum -c - \
    && python3 -c "import zipfile; zipfile.ZipFile('/tmp/ort.nupkg').extractall('/tmp/ort')" \
    && cp /tmp/ort/build/native/include/*.h /usr/local/include/ \
    && cp /tmp/ort/runtimes/linux-x64/native/libonnxruntime.so /usr/local/lib/libonnxruntime.so.${ORT_VERSION} \
    && cp /tmp/ort/runtimes/linux-x64/native/libonnxruntime_providers_shared.so /usr/local/lib/ \
    && ln -sf libonnxruntime.so.${ORT_VERSION} /usr/local/lib/libonnxruntime.so.1 \
    && ln -sf libonnxruntime.so.1 /usr/local/lib/libonnxruntime.so \
    && ldconfig && rm -rf /tmp/ort /tmp/ort.nupkg

# A user matching the host user, so files built into the bind-mounted repos are not root-owned.
RUN groupadd -g ${GID} dev 2>/dev/null || true \
    && useradd -m -u ${UID} -g ${GID} -s /bin/bash dev \
    && echo "dev ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/dev
USER dev
WORKDIR /ws
RUN echo 'source /opt/ros/humble/setup.bash' >> /home/dev/.bashrc
CMD ["sleep", "infinity"]
