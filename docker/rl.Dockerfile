ARG BASE_IMAGE=jussikalliola/nano-ros2-orbslam3:arm64
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends pybind11-dev \
    && apt-get clean

COPY rl/requirements.txt /tmp/rl_requirements.txt
RUN python3 -m pip install --ignore-installed -r /tmp/rl_requirements.txt
