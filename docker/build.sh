#!/bin/bash
# Build (1) the upstream ROS node unchanged and (2) the synthetic harness.
set -e
source /opt/ros/noetic/setup.bash
SRC=/opt/quest/src
OUT=/opt/quest/bin
mkdir -p $OUT
# OpenCV 4.2.0 + xfeatures2d from /usr/local (docker/build_opencv.sh) takes precedence over the system copy.
export PKG_CONFIG_PATH=/usr/local/lib/pkgconfig:$PKG_CONFIG_PATH
PKG="roscpp cv_bridge image_transport message_filters"
CF="-O3 -std=c++14 -I/usr/local/include/opencv4 -I/usr/include/eigen3 $(pkg-config --cflags $PKG)"
LIBS="-L/usr/local/lib -Wl,-rpath,/usr/local/lib -lopencv_xfeatures2d -lopencv_calib3d -lopencv_features2d -lopencv_flann -lopencv_highgui -lopencv_imgcodecs -lopencv_imgproc -lopencv_core $(pkg-config --libs $PKG) -larmadillo -lboost_system"
# OpenCV 4 dropped CV_BGR2GRAY from the C++ headers: force-include the legacy constants.
FIX="-include opencv2/imgproc/types_c.h"
# OpenCV 4: DrawMatchesFlags became an enum class, so drawKeypoints(..., 4) no longer
# compiles. Patch a build copy (the two bare "4" flag arguments -> DrawMatchesFlags(4)).
sed -E 's|^([[:space:]]*)4([[:space:]]*(//.*)?)$|\1DrawMatchesFlags(4)\2|' $SRC/QuEst.cpp > /opt/quest/build/QuEst_ocv4.cpp
diff $SRC/QuEst.cpp /opt/quest/build/QuEst_ocv4.cpp || true
echo "[build] upstream ROS node QuEst.cpp"
g++ $CF $FIX /opt/quest/build/QuEst_ocv4.cpp -o $OUT/quest_ros_node $LIBS
bash /opt/quest/docker/strip_debug.sh /opt/quest/build/QuEst_ocv4.cpp /opt/quest/build/QuEst_nodebug.cpp
echo "[build] harness"
g++ $CF $FIX -I/opt/quest/build /opt/quest/docker/quest_harness.cpp -o $OUT/quest_harness $LIBS
ls -la $OUT
