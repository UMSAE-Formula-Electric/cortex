# Development and build image for the cortex workspace.
#
#   docker build -t cortex-dev docker/
#   docker run --rm -it -v "$PWD":/workspace/src/cortex -w /workspace cortex-dev
#
# The repository is mounted at /workspace/src/cortex, so build/, install/ and log/ land in
# /workspace inside the container and never in the repository.
FROM ros:humble-ros-base

# clang-tidy and clangd 15 on purpose: the repository's .clang-tidy uses the dictionary form of
# CheckOptions, which version 14 (the Ubuntu 22.04 default) cannot parse.
RUN apt-get update && apt-get install -y --no-install-recommends \
    clang-format \
    clang-tidy-15 \
    clangd-15 \
    ros-humble-can-msgs \
    ros-humble-foxglove-bridge \
    ros-humble-ros2-socketcan \
    libpcl-dev \
  && rm -rf /var/lib/apt/lists/* \
  && ln -s /usr/bin/clang-tidy-15 /usr/local/bin/clang-tidy \
  && ln -s /usr/bin/clangd-15 /usr/local/bin/clangd

WORKDIR /workspace
