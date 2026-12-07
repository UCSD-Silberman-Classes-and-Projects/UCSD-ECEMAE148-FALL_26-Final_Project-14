# WALLE
MAE/ECE 148 Final Project, Team 14

Building an Autonmously Field Inspection Robot. 
Using ROS2 Jazzy Docker Image given in class. Code written and tested by Grace X. 
Video Demonstration: https://youtu.be/D9LbIpF8ws8 
_________
Locate the following 2 files in ucsd_robocar_nav2_pkg/ucsd_robocar_nav2_pkg/:  
**field_grid_mapper.py** 
- subscribes to IMU topic /oak/imu/data and YOLO detections on topic /walle/detections. 
- integrates estimated postion and updates the grid. saves grid as CSV and JSON when Ctrl+C.

**oak_yolo_publisher.py** 
- launches the camera with YOLO model  
- make sure to set camera = MOCK when running python manage.py in the first terminal   

Locate and modify the following 2 files:   
**setup.py** and **package.xml**   
Ensure that the converted detection model best.rvc2.tar.xz exists at /home/projects/walle/models/best.rvc2.tar.xz inside Docker. Download the file best.rvc2.tar.xz 
```
mkdir -p ~/walle/models
scp ~/Downloads/best.rvc2.tar.xz \
pi@ucsdrobocar-148-14.local:~/walle/models/
```
Instructions for activating Docker, required for running terminal 2 and 3:
```
ssh pi@ucsdrobocar-148-#.local
docker start robocar_team#
docker cp ~/.Xauthority robocar_team14:/tmp/.Xauthority
docker exec -it \
  -e DISPLAY=$DISPLAY \
  -e XAUTHORITY=/tmp/.Xauthority \
  robocar_team# bash
source_ros2
build_ros2
```

## Terminal 1
### Directions for running
No need to enter Docker for this terminal.
```
conda deactivate
source ~/env/bin/activate
cd ~/mycar
nano ~/mycar/myconfig.py
```
Inside config, ensure the following: 
```
CAMERA_TYPE = "MOCK"
USE_JOYSTICK_AS_DEFAULT = True 
AUTO_RECORD_ON_THROTTLE = False
```
save the config file, then drive the car (can be replaced with autonomous navigation)
```
python3 manage.py drive
```
This terminal will allow the user to manually drive the car through the intended inspection field. It will not launch the camera. The camera will be launched in the second terminal. 

## Terminal 2
### Directions for running
```
source_ros2
build_ros2
ros2 run ucsd_robocar_nav2_pkg oak_yolo_publisher
ros2 topic echo /oak/imu/data --once
ros2 topic echo /walle/detections --once
```
This terminal launches the oak_yolo_publisher.py and publishes the IMU and detection data from the Oak D Lite camera. 

## Terminal 3
### Directions for running
```
cd /home/projects/ros2_ws
build_ros2 
source_ros2 

ros2 run ucsd_robocar_nav2_pkg field_grid_mapper \
  --ros-args \
  -p speed_mps:=0.5 \
  -p cell_size:=1.0 \
  -p confidence_threshold:=0.5
```
Expect:
WALLE Field Grid Mapper started
Odometry topic: /odom
Detection topic: /oak/nn/detections
Initial position: (0, 0)

Output saved in:
'''
~/walle_output/
    field_condition_map.csv
    field_condition_map.json
'''
View spatial map with
'''
cat ~/walle_output/field_condition_map.csv
'''
_________
## Package will accomplish the following: 
AI based detection on OAK-D camera: train model to identify upright cones, fallen cones, golf ball
Condition mapping: start with empty map; associate detections with GPS locations and update a spatial grid with numbers corresponding to object & condition
if cone obstructs planned path, record condition and return to starting point as route cannot be safely completed. 
At the end of trip, returns grid map with values correctly describing the condition of the field

### To do so, package will:
process image data from OAD-D Lite camera and when object of interest is detected, return a specific number. e.g.
- Upright cone: return 1 (detected class = 0)
- Fallen cone: return 2 (detected class = 1)
- Golf ball: return 3 (detected class = 2)
Robocar starts at the corner of a square field and divide the field into grids. Initialize all grid cell value at 0. Within each grid cell that the robocar visits, it will save a number for that grid cell depending on what the camera detected. 
Robocar makes it way through all grid cells through a predetermined path. At the last grid cell, it will return a "condition map" in which all grid cells have updated values.
_________

#### Example of a 2x2 grid with the field divided into 4:

##### Initial condition map:

|_0_|_0_|   
|_0_|_0_|  


##### Final condition map:

|_1_|_2_|   
|_3_|_1_|


Where upright cone is detected in 2 places, 1 fallen cone is detected in top right, and a golf ball detected in bottom left.   

## Troubleshooting
#### Topic doesn't exist / doesn't detect condition:
After launching the oak_yolo_publisher, check that the following ros topics exist:
```
/oak/imu/data
/walle/detections
```
With the code:
```
ros2 topic list -t
ros2 topic echo /oak/imu/data --once
ros2 topic echo /walle/detections --once
```
#### Robot doesn't move:
Double check controller is connected with 
```
bluetoothctl
```
and ensure that the config file is modified. 
#### Cannot open camera / camera doesn't exist:
- ensure that DonkeyCar config has camera set as MOCK. Only one terminal (oak_yolo_publisher) should open and operate the camera
- ensure that the camera is connected by a blue usb to the blue usb port on rpi. This ensures that the large amounts of data can be processed by rpi.

#### Spatial map doesn't match the actual condition
- The robot's initial position is the origin, with its forward direction being +y and its right being +x.
- The code assumes that the robot moves at a constant velocity (this parameter can be adjusted; the default is 0.5 m/s). Hence, if the robot deviates from a constant velocity specified in the code, it will not generate a correct condition map as the localization would be off. 
- Try to drive the robot at a constant velocity that matches what you specified in the code.
- Alternate ways of localizing involves using the GPS which would then allow you to drive at the pace you want, as the GPS gives you the (x,y) location direction. This is only for outdoor condition mapping, and places strict requirements on the GPS used and its accuracy out in the field. For these reasons, this package doesn't include GPS autonomous navigation. 

## References: 
- Package used in completing ROS laps (PID control + camera to ensure car stays to the right of center yellow line on track): docker pull ghcr.io/ucsd-silberman-classes-and-projects/ucsd_robocar:stable
- YOLO AI Detection model trained on RoboFlow by Amelie T
- ChatGPT used in code generation: formatting ROS nodes, interpreting IMU/detection data from the ros topics and integrating camera capabilities into the files. 


