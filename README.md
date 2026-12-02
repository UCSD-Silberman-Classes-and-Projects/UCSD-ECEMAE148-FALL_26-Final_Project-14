# WALLE
MAE/ECE 148 Final Project, Team 14

Building an Autonmously Field Inspection Robot. 
Using ROS2 Jazzy Docker Image given in class. 
_________
Copy and paste the files ucsd_robocar_nav2_pkg/ucsd_robocar_nav2_pkg/field_grid_mapper.py \
- subscribes to IMU, YOLO detections on /walle/detections\
- integrates estimated postion and updates the grid. saves grid as CSV and JSON when Ctrl+C.\

oak_yolo_publisher.py\
- launches the camera with YOLO model \
- make sure to set camera = MOCK when running python manage.py in the first terminal \

Update the files setup.py and package.xml

sudo apt install ros-humble-vision-msgs \
cd /home/projects/ros2_ws \
build_ros2 \
_________
ssh pi@ucsdrobocar-148-14.local

mkdir -p ~/walle/models \
in mac:  \
scp ~/Downloads/best.rvc2.tar.xz \

pi@ucsdrobocar-148-14.local:~/walle/models/ \
intended model file path inside Docker: \ 
/home/projects/walle/models/best.rvc2.tar.xz \

_________

Inside Docker Container: (instead of GPS to estimate position) \
cd /home/projects/ros2_ws

build_ros2 \
start camera/YOLO and DonkeyCar driving controller as usual \
source_ros2 \

ros2 run ucsd_robocar_nav2_pkg field_grid_mapper \
  --ros-args \
  -p imu_topic:=/YOUR_IMU_TOPIC \
  -p detection_topic:=/walle/detections \
  -p speed_mps:=0.5 \
  -p cell_size:=1.0 \
  -p confidence_threshold:=0.60 \
  -p gyro_axis:=z
_________
source_ros2
ros2 topic list -t
ros2 topic list -t | grep -Ei 'imu|oak|camera|detection'
Look for camera detection topic, something like /oak/nn/detections [vision_msgs/msg/Detection2DArray]
replace script with the actual topic name 
ros2 topic echo /oak/nn/detections --once

ros2 node list
ls /home/projects/ros2_ws/src/ucsd_robocar_hub2/ucsd_robocar_sensor2_pkg/launch/
_________
Expect:
WALLE Field Grid Mapper started
Odometry topic: /odom
Detection topic: /oak/nn/detections
Initial position: (0, 0)

Output saved in:
~/walle_output/
    field_condition_map.csv
    field_condition_map.json
_________

Package will accomplish the following: 
Autonomous navigation by following predefined GPS waypoints across field
AI based detection on OAK-D camera: train model to identify upright cones, fallen cones, golf ball
Condition mapping: start with empty map; associate detections with GPS locations and update a spatial grid with numbers corresponding to object & condition
if cone obstructs planned path, record condition and return to starting point as route cannot be safely completed. 
At the end of trip, returns grid map with values correctly describing the condition of the field
_________

To do so, package will:
process image data from OAD-D Lite camera and when object of interest is detected, return a specific number. e.g.
- Upright cone: return 1
- Fallen cone: return 2
- Golf ball: return 3
Robocar starts at the corner of a square field and divide the field into grids. Initialize all grid cell value at 0. Within each grid cell that the robocar visits, it will save a number for that grid cell depending on what the camera detected. 
Robocar makes it way through all grid cells through a predetermined path. At the last grid cell, it will return a "condition map" in which all grid cells have updated values.
_________

Example of a 2x2 grid with the field divided into 4:
_________
Initial condition map:
_________
|_0_|_0_|   
|_0_|_0_|  

_________
Final condition map:
_________
|_1_|_2_|   
|_3_|_1_|
_________

Where upright cone is detected in 2 places, 1 fallen cone is detected in top right, and a golf ball detected in bottom left.   


References: 
Package used in completing ROS laps (PID control + camera to ensure car stays to the right of center yellow line on track): docker pull ghcr.io/ucsd-silberman-classes-and-projects/ucsd_robocar:stable
YOLO AI Detection model trained on RoboFlow

