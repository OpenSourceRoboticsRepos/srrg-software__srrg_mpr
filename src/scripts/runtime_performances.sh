#!/bin/bash

pdp_command="rosrun srrg_projective_icp pdp_tracker_app -t /camera/depth/image -rgbt /camera/rgb/image_color -o runtime_test.txt -time-stats runtime-stats.txt $1"

for i in `seq 1 100`;
do
    $pdp_command
done
