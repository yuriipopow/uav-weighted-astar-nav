#!/bin/bash
for _ in $(seq 60); do
  sleep 1
  wmctrl -r 'Gazebo' -b remove,maximized_vert,maximized_horz 2>/dev/null
  wmctrl -r 'Gazebo' -e 0,0,0,960,1080 2>/dev/null
  wmctrl -r 'RViz' -b remove,maximized_vert,maximized_horz 2>/dev/null
  wmctrl -r 'RViz' -e 0,960,0,956,1050 2>/dev/null
done
