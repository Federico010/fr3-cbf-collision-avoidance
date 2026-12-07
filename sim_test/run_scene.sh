#!/bin/bash
# usage (inside the Docker image of this repository): run_scene.sh <mode cbf|bypass> <variant fixed|orig> <out.json> <seconds>
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=$1; VAR=$2; OUT=$3; DUR=$4; export QT_QPA_PLATFORM=offscreen
source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash
mkdir -p /tmp/ow && cd /tmp/ow && cp -r /overlay_src/src . 
[ "$VAR" = orig ] && git -C src/tas show 0ae0fd1:franka_experiments/franka_experiments/nodes/cbf_avoidance_controller.py > src/tas/franka_experiments/franka_experiments/nodes/cbf_avoidance_controller.py
colcon build --packages-select hrc_msgs franka_simulation franka_experiments >/dev/null 2>&1; source install/setup.bash
pip3 install --user -q qpsolvers cvxopt 2>/dev/null
S=$(ros2 pkg prefix franka_experiments)/share/franka_experiments
P=$(ros2 pkg prefix franka_description)/share/franka_description; xacro $P/robots/fr3/fr3.urdf.xacro hand:=true > /tmp/fr3.urdf
python3 -c "import yaml; yaml.safe_dump({'/**':{'ros__parameters':{'robot_description':open('/tmp/fr3.urdf').read()}}}, open('/tmp/rsp.yaml','w'))"
ros2 run robot_state_publisher robot_state_publisher --ros-args -r __ns:=/NS_1 -r /NS_1/tf:=/tf -r /NS_1/tf_static:=/tf_static --params-file /tmp/rsp.yaml > /tmp/rsp.log 2>&1 &
sleep 2
python3 $HERE/tas_scene.py $MODE /dev/null $((DUR+10)) plant > /tmp/plant.log 2>&1 &
python3 $HERE/tas_scene.py $MODE $OUT $DUR camera > /tmp/scene.log 2>&1 &
SCENE=$!
sleep 2
sed 's/^\(\s*\)visualize: true/\1visualize: false/' $S/config/fr3_distance.yaml > /tmp/fr3_distance_noviz.yaml
ros2 run franka_experiments real_time_distance --ros-args -p robot_config_path:=/tmp/fr3_distance_noviz.yaml -p camera_extrinsics_path:=$S/config/camera_extrinsics.yaml > /tmp/rtd.log 2>&1 &
ros2 run franka_experiments cbf_avoidance_controller > /tmp/cbf.log 2>&1 &
ros2 run franka_experiments ee_pentagon_velocity_commander --ros-args -p tracking_topic:=/NS_1/tracking_qdot -p joint_state_topic:=/NS_1/joint_states > /tmp/pent.log 2>&1 &
wait $SCENE
cat /tmp/scene.log | tail -2; mkdir -p /out/logs_${MODE}_${VAR}; cp /tmp/*.log /out/logs_${MODE}_${VAR}/ 2>/dev/null; for f in rtd cbf pent plant; do echo "--- $f"; grep -i -E "error|exception|traceback" /tmp/$f.log | head -3; done
