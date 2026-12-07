#!/bin/bash
# Once, on the Orin: what nav.sh explore needs beyond the floor stack (done by hand 2026-12-07).
#   GLIM 1.2.2 (koide3's apt, CUDA 12.6 = JetPack 6) and GLIM_ext from source with our patch
#   (ScanContext: crash guard, robust loop factor, loops checked against odometry), FAST-LIO2 front-end on.
#   CMU FAR (route planner) + terrain_analysis_ext from the Go2 stack terrainAnalysis already came from.
# Builds at 2 jobs and lowest priority: the 8 GB is shared with the live stack.
set -e
curl -s https://koide3.github.io/ppa/setup_ppa.sh -o /tmp/setup_ppa.sh && sudo bash /tmp/setup_ppa.sh
sudo apt-get install -y ros-humble-glim-ros-cuda12.6 libmetis-dev
sudo ldconfig
export MAKEFLAGS=-j2
source /opt/ros/humble/setup.bash

mkdir -p ~/glim/ws/src && cd ~/glim/ws/src
[ -d glim_ext ] || git clone https://github.com/koide3/glim_ext.git
cd glim_ext && git checkout 2dd2193
git -c url."https://github.com/".insteadOf="git@github.com:" submodule update --init --recursive
git apply "$(dirname "$(realpath "$0")")/glim_ext-lite3.patch" 2>/dev/null || echo "(patch already applied?)"
cd ~/glim/ws && nice -n 19 colcon build --packages-select glim_ext --parallel-workers 1 --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DENABLE_FASTLIO2=ON -DENABLE_SCAN_CONTEXT=ON

cd ~/cmu_ws
[ -d autonomy_stack_go2 ] || git clone --filter=blob:none --sparse -b foxy-humble \
    https://github.com/jizhang-cmu/autonomy_stack_go2.git
cd autonomy_stack_go2 && git sparse-checkout add src/route_planner/far_planner src/route_planner/visibility_graph_msg \
    src/route_planner/graph_decoder src/base_autonomy/terrain_analysis_ext
cd ~/cmu_ws && nice -n 19 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --packages-select visibility_graph_msg far_planner graph_decoder terrain_analysis_ext
