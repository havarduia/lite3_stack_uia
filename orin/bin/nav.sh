#!/bin/bash
# nav.sh run FLOOR | explore | stop | state - Nav2 on the Orin: it plans (Smac) and drives (MPPI).
# explore: no floor map (perception's env/start_nav2_explore.sh). CMU FAR routes into the unknown and Nav2
# walks to each of its waypoints (orin_explore.yaml over orin_nav2.yaml); GLIM_ext maps the run, saved on
# stop to ~/maps/explore_<time>/glim (GLIM writes /tmp/dump on exit; glim_config/, orin/glim_ext-lite3.patch).
# Before the first explore, once: orin/setup_explore.sh (FAR and GLIM_ext builds).
# Started over ssh by perception's env/start_nav2_map.sh, which first copies the
# floor's map to ~/lite3_maps/FLOOR/. `run` lives as long as that ssh: when perception's Nav2 stops,
# ssh ends, stdin closes and everything here stops with it. Needs FAST-LIO2 (lio_live) and
# cloud_locate with the floor's cloud (perception's lio_relay map). Output: ~/nav/FLOOR_<time>.log.
PIDS=/tmp/orin_nav.pids
stop() {
    [ -s $PIDS ] || return 0
    # GLIM writes its map to /tmp/dump as it exits: SIGINT, and time for that before the rest is killed
    g=$(pgrep -f "lib/glim_ros/[g]lim_rosnode")
    if [ -n "$g" ]; then
        kill -INT $g
        for _ in $(seq 120); do kill -0 $g 2>/dev/null || break; sleep 0.5; done
    fi
    kill -TERM $(cat $PIDS) 2>/dev/null
    sleep 3
    kill -KILL $(cat $PIDS) 2>/dev/null
    rm -f $PIDS
    if [ -d /tmp/dump ]; then
        d=~/maps/explore_$(date +%Y%m%d_%H%M%S)
        mkdir -p $d && mv /tmp/dump $d/glim && echo "GLIM map: $d/glim"
    fi
}
case "$1" in
run|explore)
    if [ "$1" = run ]; then
        floor=${2:?usage: nav.sh run FLOOR}
        map=~/lite3_maps/$floor/map.yaml
        [ -f "$map" ] || { echo "no map $map"; exit 1; }
    else
        floor=explore
    fi
    stop
    source /opt/ros/humble/setup.bash
    source ~/cmu_ws/install/setup.bash
    source ~/glim/ws/install/setup.bash
    export ROS_DOMAIN_ID=42
    mkdir -p ~/nav
    stamp=$(date +%Y%m%d_%H%M%S)
    log=~/nav/${floor}_$stamp.log
    cd ~/bin
    P="--ros-args --params-file orin_nav2.yaml"
    X=""
    [ $floor = explore ] && X=orin_explore.yaml && P="$P --params-file $X"
    # CMU's terrainAnalysis parameters, with the two the bridge showed wrong for our lidar height,
    # and his height: above 0.7 m he walks under it (CMU's 1.5 m made overhangs in doors obstacles).
    # clearDyObs: points within noDecayDis never fade, so standing beside a chair grew a 1.4 m patch
    # he could walk through (strip_frames, 2026-11-02); this clears what later scans see through.
    # noDecayDis stays 1.5: 0.6 was tried 2026-11-16 and he walked into things (docs/navigation.md)
    # DyObsVFOV: the band, in the lidar's own frame, where a remembered point should be seen again and is
    # dropped if not. CMU's +-16 fits their level Velodyne; the Mid-360 sees -7..52 tilted 20 deg down, so
    # +-16 never re-checked anything above ~0.4 m ahead: a person who left stayed (2026-12-03). The bottom
    # is 0, not -7: the scan is sparse at its edge, and with -7 an 18 cm battery 0.5 m ahead was dropped.
    ta=$(sed -n 's/.*name="\([^"]*\)" value="\([^"]*\)".*/-p \1:=\2/p' \
         ~/cmu_ws/src/terrain_analysis/launch/terrain_analysis.launch)
    {
        ~/cmu_ws/install/lite3_terrain/lib/lite3_terrain/terrain_level >> $log 2>&1 & echo $!
        ~/cmu_ws/install/terrain_analysis/lib/terrain_analysis/terrainAnalysis --ros-args $ta \
            -p maxElevBelowVeh:=-0.9 -p noDecayDis:=1.5 -p vehicleHeight:=0.7 -p clearDyObs:=true \
            -p minDyObsVFOV:=0.0 -p maxDyObsVFOV:=52.0 >> $log 2>&1 & echo $!
        L=/opt/ros/humble/lib
        if [ $floor = explore ]; then
            python3 orin_nav.py explore >> $log 2>&1 & echo $!
            I=~/cmu_ws/install
            # CMU's real-robot settings (system_real_robot_with_route_planner.launch); 'level' is our world
            # frame (terrain_level), CMU's is map
            $I/terrain_analysis_ext/lib/terrain_analysis_ext/terrainAnalysisExt --ros-args \
                -p checkTerrainConn:=true >> $log 2>&1 & echo $!
            # terrainAnalysis(Ext) stamp their clouds 'map'; exploring, map = odom = level (orin_nav.py explore)
            $L/tf2_ros/static_transform_publisher --frame-id map --child-frame-id level >> $log 2>&1 & echo $!
            # -r __node: default.yaml is keyed far_planner; unnamed, the node is far_planner_node and gets
            # none of it (it then opened an OpenCV window and died: no display)
            $I/far_planner/lib/far_planner/far_planner --ros-args -r __node:=far_planner \
                --params-file $I/far_planner/share/far_planner/config/default.yaml -p world_frame:=level \
                -r /odom_world:=/state_estimation -r /terrain_cloud:=/terrain_map_ext \
                -r /scan_cloud:=/terrain_map -r /terrain_local_cloud:=/registered_scan >> $log 2>&1 & echo $!
            $L/glim_ros/glim_rosnode --ros-args -p config_path:=$HOME/bin/glim_config >> $log 2>&1 & echo $!
        else
            python3 orin_nav.py >> $log 2>&1 & echo $!
            $L/nav2_map_server/map_server $P -p yaml_filename:=$map >> $log 2>&1 & echo $!
        fi
        $L/nav2_planner/planner_server $P >> $log 2>&1 & echo $!
        $L/nav2_controller/controller_server $P -r cmd_vel:=cmd_vel_nav >> $log 2>&1 & echo $!
        $L/nav2_behaviors/behavior_server $P -r cmd_vel:=cmd_vel_nav >> $log 2>&1 & echo $!
        $L/nav2_bt_navigator/bt_navigator $P >> $log 2>&1 & echo $!
        $L/nav2_collision_monitor/collision_monitor $P >> $log 2>&1 & echo $!
        $L/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_orin_nav \
            --params-file orin_nav2.yaml ${X:+--params-file $X} >> $log 2>&1 & echo $!
    } > $PIDS
    echo "orin nav up on $floor: $(tr '\n' ' ' < $PIDS), log $log"
    trap 'stop; exit 0' TERM INT HUP
    # until perception's ssh ends; waited on so a TERM is heard at once. Through fd 3: a background
    # job's own stdin is /dev/null
    exec 3<&0
    cat <&3 > /dev/null &
    wait $!
    stop
    echo "orin nav stopped" ;;
stop)
    stop; echo stopped ;;
state)
    [ -s $PIDS ] && ps -o pid,pcpu,rss,cmd -p "$(paste -sd, $PIDS)" | cut -c1-110 || echo "not running" ;;
*)
    echo "usage: nav.sh run FLOOR | explore | stop | state"; exit 2 ;;
esac
