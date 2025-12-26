#!/bin/bash
echo "Activating development of ${PWD##*/}"
source ~/${PWD##*/}/devel/setup.bash
echo $ROS_PACKAGE_PATH
