FROM ubuntu:22.04

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake ninja-build libeigen3-dev libgoogle-glog-dev libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /G3Reg
