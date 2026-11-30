# Build environment for the RoadSense pipeline (Jenkinsfile agent and scripts/ci_local.sh).
# Base image from the ECR mirror of Docker Hub's library images (Docker Hub rate-limits pulls).
ARG BASE_IMAGE=public.ecr.aws/docker/library/ubuntu:22.04
FROM ${BASE_IMAGE}
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git ca-certificates curl \
      clang-format clang-tidy \
      libopencv-dev libeigen3-dev libspdlog-dev libfmt-dev nlohmann-json3-dev libgtest-dev libgmock-dev \
      libbenchmark-dev libimgui-dev libglfw3-dev libgl-dev xvfb xauth \
      openjdk-17-jdk-headless maven python3 \
      gcc-arm-none-eabi binutils-arm-none-eabi qemu-system-arm cppcheck \
    && rm -rf /var/lib/apt/lists/*
COPY --from=ghcr.io/astral-sh/uv:0.4.30 /uv /usr/local/bin/uv
RUN uv --version
# Jenkins runs steps as the host's uid; give caches a writable home.
ENV HOME=/tmp/home UV_CACHE_DIR=/tmp/home/.cache/uv
