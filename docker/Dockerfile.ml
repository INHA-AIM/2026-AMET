FROM ros:jazzy-ros-base-noble AS ros_base

ARG USER_UID=1000
ARG USER_GID=1000
ARG ONNXRUNTIME_PACKAGE=onnxruntime
ARG NCNN_VERSION=20260526

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      libgl1 \
      libopencv-dev \
      python3-colcon-common-extensions \
      python3-opencv \
      python3-pip \
      python3-pytest \
      python3-rosdep \
      python3-venv \
      ripgrep \
      ros-jazzy-ament-cmake-python \
      ros-jazzy-geometry-msgs \
      ros-jazzy-launch-ros \
      ros-jazzy-nav-msgs \
      ros-jazzy-rosidl-default-generators \
      ros-jazzy-sensor-msgs \
      shellcheck \
      sudo \
    && rm -rf /var/lib/apt/lists/*

# Python과 ROS 사이에서 segmentation mask를 복사하지 않도록 C++ 노드가
# NCNN을 직접 호출한다. 모델을 export한 Python ncnn 패키지와 같은 릴리스를 쓴다.
RUN git clone --depth 1 --branch "${NCNN_VERSION}" \
      https://github.com/Tencent/ncnn.git /tmp/ncnn \
    && cmake -S /tmp/ncnn -B /tmp/ncnn/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DNCNN_BUILD_BENCHMARK=OFF \
      -DNCNN_BUILD_EXAMPLES=OFF \
      -DNCNN_BUILD_TESTS=OFF \
      -DNCNN_BUILD_TOOLS=OFF \
      -DNCNN_VULKAN=OFF \
    && cmake --build /tmp/ncnn/build --parallel \
    && cmake --install /tmp/ncnn/build \
    && rm -rf /tmp/ncnn

RUN python3 -m venv --system-site-packages /opt/amet-ml \
    && /opt/amet-ml/bin/pip install --no-cache-dir -r /dev/null

COPY docker/requirements-ml.txt /tmp/requirements-ml.txt
RUN /opt/amet-ml/bin/pip install --no-cache-dir -r /tmp/requirements-ml.txt \
    && /opt/amet-ml/bin/pip install --no-cache-dir "${ONNXRUNTIME_PACKAGE}>=1.20,<2"
# torch requires a recent setuptools, while colcon-core still requires <80.
RUN /opt/amet-ml/bin/pip install --no-cache-dir "setuptools>=77,<80"

RUN existing_user="$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
    if [ -n "${existing_user}" ]; then \
      if [ "${existing_user}" != ros ]; then \
        usermod --login ros "${existing_user}"; \
        usermod --home /home/ros --move-home ros; \
      fi; \
    else \
      existing_group="$(getent group "${USER_GID}" | cut -d: -f1)"; \
      if [ -z "${existing_group}" ]; then \
        groupadd --gid "${USER_GID}" ros; \
        existing_group=ros; \
      fi; \
      useradd --uid "${USER_UID}" --gid "${existing_group}" --create-home --shell /bin/bash ros; \
    fi \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' >/etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros

COPY docker/entrypoint.sh /usr/local/bin/amet-entrypoint
COPY docker/colcon-ml /usr/local/bin/colcon
RUN chmod +x /usr/local/bin/amet-entrypoint /usr/local/bin/colcon

ENV PATH="/opt/amet-ml/bin:${PATH}"
USER ros
WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/amet-entrypoint"]
CMD ["bash"]
