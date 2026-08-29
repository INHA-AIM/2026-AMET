FROM ros:jazzy-ros-base-noble AS ros_base

ARG USER_UID=1000
ARG USER_GID=1000
ARG ONNXRUNTIME_PACKAGE=onnxruntime

RUN apt-get update && apt-get install -y --no-install-recommends \
      git \
      libgl1 \
      python3-colcon-common-extensions \
      # OpenCV **C++ 개발 헤더**. python3-opencv 는 파이썬 바인딩만 준다.
      # amet_traffic_light / amet_yellow_centerline 의 CMakeLists 가
      # find_package(OpenCV REQUIRED ...) 를 하므로 이게 없으면 CI 가
      # "FindOpenCV.cmake 를 못 찾는다" 로 죽는다.
      libopencv-dev \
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

RUN python3 -c "import cv2; print('OpenCV Python', cv2.__version__)"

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
