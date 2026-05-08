#!/bin/bash

source /opt/ros/noetic/setup.bash

if [ -f /home/lab/kuavo-ros-opensource/devel/setup.bash ]; then
    source /home/lab/kuavo-ros-opensource/devel/setup.bash
fi

source /home/lab/miniconda3/etc/profile.d/conda.sh
conda activate vr

cd /home/lab/kuavo-ros-opensource/src/kuavo_vr/televuer

printf '\n' | python vr.py
