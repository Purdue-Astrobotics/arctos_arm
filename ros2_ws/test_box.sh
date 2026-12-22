# Usage: 'source test_box'
# Spawns in the pick_object used for pick and place demo

ros2 run ros_gz_sim create -name pick_object -file /workspace/ros2_ws/src/arctos_description/urdf/pick_object.sdf \
  -x 0 -y 0.10 -z 0.78