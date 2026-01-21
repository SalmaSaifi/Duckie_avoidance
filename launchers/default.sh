#!/bin/bash

source /environment.sh

# Initialize launch file
dt-launchfile-init

# Launch the fusion node
rosrun fusion_agent fusion_node.py

# Wait for the process to finish gracefully
dt-launchfile-join
