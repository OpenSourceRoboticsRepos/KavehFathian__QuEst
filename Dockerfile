# QuEst (RAL 2018) - quaternion-based 5-point relative pose, C++ port (QuEst.cpp, ROS 1 node)
#
# Builds the upstream ROS 1 node unchanged (Noetic, OpenCV 4.2 + contrib, Eigen, Armadillo),
# plus a synthetic benchmark harness (docker/quest_harness.cpp) that calls the solver's
# static methods directly, and fetches the authors' public MATLAB toolbox to run it in
# GNU Octave on the same problems for comparison. CPU only, no ROS master needed.
#
# Build:
#   docker build --progress=plain -t osrr/kavehfathian__quest:demo .
# Run (default: 1000 trials per noise level, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo
#   docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo /opt/quest/docker/run_demo.sh 5000
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
# Ubuntu mirror connections drop occasionally during the ~200 MB download: retry.
RUN echo "Acquire::Retries \"10\";" > /etc/apt/apt.conf.d/80-retries
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential pkg-config libeigen3-dev libarmadillo-dev \
        libopencv-dev libopencv-contrib-dev \
        ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-message-filters \
        octave curl unzip ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Authors' MATLAB implementation (linked from the README; Google Drive, ~90 kB).
# Fail-soft: if the link has rotted the C++ benchmark still runs and the comparison is skipped.
ARG MATLAB_ZIP_ID=0B1PHbTe1WShlNmI1NEdmb1lMcU0
RUN mkdir -p /opt/quest/matlab && cd /tmp \
    && (curl -fsSL -A "Mozilla/5.0" "https://drive.google.com/uc?export=download&id=${MATLAB_ZIP_ID}" -o quest_matlab.zip \
        && unzip -q quest_matlab.zip -d /opt/quest/matlab && rm quest_matlab.zip \
        && ls /opt/quest/matlab/QuEst/QuEst_5Pt_Ver5_2.m) \
    || (echo "WARNING: MATLAB toolbox download failed" && rm -rf /opt/quest/matlab)

RUN apt-get update && apt-get install -y --no-install-recommends cmake && rm -rf /var/lib/apt/lists/*
COPY docker/build_opencv.sh /opt/quest/build_opencv.sh
RUN bash /opt/quest/build_opencv.sh

COPY QuEst.cpp /opt/quest/src/QuEst.cpp
COPY docker/ /opt/quest/docker/
RUN mkdir -p /opt/quest/build && cp -r /opt/quest/docker/octave_shim /opt/quest/octave_shim \
    && bash /opt/quest/docker/build.sh

CMD ["/opt/quest/docker/run_demo.sh"]
