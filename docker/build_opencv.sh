#!/bin/bash
# Ubuntu/Debian strip the nonfree xfeatures2d module (SURF, used by QuEst.cpp) from
# libopencv-contrib-dev. Build OpenCV 4.2.0 (same version as the system one that
# cv_bridge links) with contrib xfeatures2d and OPENCV_ENABLE_NONFREE into /usr/local.
set -e
V=4.2.0
cd /tmp
# download to a file with resume + retries (GitHub connections were dropping mid-transfer)
fetch() { for i in $(seq 1 10); do if curl -fsSL -C - --retry 5 -o "$2" "$1"; then gzip -t "$2" && return 0; rm -f "$2"; fi; echo "retry $i: $1"; sleep 5; done; return 1; }
fetch https://github.com/opencv/opencv/archive/refs/tags/$V.tar.gz opencv.tgz
fetch https://github.com/opencv/opencv_contrib/archive/refs/tags/$V.tar.gz contrib.tgz
tar xzf opencv.tgz && tar xzf contrib.tgz && rm opencv.tgz contrib.tgz
mkdir -p opencv-$V/build && cd opencv-$V/build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
  -DOPENCV_EXTRA_MODULES_PATH=/tmp/opencv_contrib-$V/modules \
  -DBUILD_LIST=core,imgproc,imgcodecs,highgui,features2d,calib3d,flann,xfeatures2d \
  -DOPENCV_ENABLE_NONFREE=ON -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
  -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF -DWITH_IPP=OFF \
  -DOPENCV_GENERATE_PKGCONFIG=ON > /tmp/opencv_cmake.log
make -j"$(nproc)" > /tmp/opencv_make.log
make install > /dev/null
ldconfig
ls /usr/local/include/opencv4/opencv2/xfeatures2d.hpp
cd / && rm -rf /tmp/opencv-$V /tmp/opencv_contrib-$V
