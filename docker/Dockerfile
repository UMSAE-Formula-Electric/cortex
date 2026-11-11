# Development and build image for the cortex workspace.
#
#   docker build -t cortex-dev docker/
#   docker run --rm -it -v "$PWD":/workspace/src/cortex -w /workspace cortex-dev
#
# The repository is mounted at /workspace/src/cortex, so build/, install/ and log/ land in
# /workspace inside the container and never in the repository.
FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    clang-format \
    clang-tidy \
    clangd \
    ros-humble-can-msgs \
    ros-humble-foxglove-bridge \
    ros-humble-ros2-socketcan \
  && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
