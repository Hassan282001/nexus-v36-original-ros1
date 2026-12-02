ARG NEXUS_REGISTRY_URL=${NEXUS_REGISTRY_URL}
ARG CS_CORE_TAG=latest
FROM ${NEXUS_REGISTRY_URL}/robot/cs/core:$CS_CORE_TAG as builder

WORKDIR /work

COPY devel/ devel/
COPY build/ build/
COPY src/ src/
COPY bin/ bin/

COPY requirements.txt requirements.txt
RUN python3 -m pip install -i http://cloud.nexusrobotics.ca:5097 --trusted-host cloud.nexusrobotics.ca --no-cache-dir -r requirements.txt

RUN cd src/lib/modern_robotics \
    && rm -rf build \
    && mkdir build \
    && cd build \
    && cmake .. \
    && make \ 
    && make install \
    && cd /work

RUN cd src/lib/vec \
    && rm -rf build \
    && mkdir build \
    && cd build \
    && cmake .. \
    && make \ 
    && make install \
    && cd /work

RUN ln -s /usr/bin/python3 /usr/bin/python

RUN apt update
RUN apt install -y iproute2 ros-noetic-rosbridge-server
RUN rm -rf /var/lib/apt/lists/*
