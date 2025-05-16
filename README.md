# Script Descriptions

## Debug Scripts

### Hello World.py
Basic script to check if Jetson Utils is working, just to debug if there is an issue with Jetson Utils. Image capture and display in loop, ergo video. It can be used to check if camera is initializing and working as intended, and if there is any hardware issue.

### CamTest.py
Again a basic script to run USB camera or CSI cameras to check hardware issues. Pipeline might need a modification if different cameras which are being tested (other than IMX219 series)

### TestJetsonInference.py
Script to test if Jetson Inference is working. It will be only displayed when a monitor is connected and would not work on headless mode. This script will detect and make a bounding box around the detection class, currently set for `Person`, and print the width of biggest bounding box around detection.

### rtsp-server2.py
Script to test if RTSP streaming is working on the device. This script streams a blank screen. Pipeline source can be modified to stream video from a camera depending the camera being used. Ensure that the IP addresses between two devices and that in the script are same.

### Stereo.py
Script to check if the stereo camera is able to give depth information of the detected object. This script will detect an object and estimate the depth using Triangulation Method File used here is `OldTriangulation.py` which is same as `Triangulation.py`, but is used only for debug scripts. 'nano' camera is used in this script to handle camera accessing and operations. Frames are handled using `OpenCV`.

### StereoTest.py
Script that works same as `Stereo.py`, but camera and frames are handled using `Jetson Utils`, instead of nano and OpenCV respectively. Also, the rendering of video output are disabled, uncommenting the lines will again enable video render, depending on left, right or both lines are uncommented. 

### OldTriangulation.py
Same as `Triangulation.py`, but is used only for Debug Scripts.

## Jetson Inference RTSP

### JetsonInferenceRTSP
This is the final file which implements object detection and follow in Yaw, Pitch and Altitude variables, i.e., depending on object location, the UAV can manuver in Yaw, Pitch or Altitude variables. This Script does not include the Attack capability. 

### JetsonInferenceRTSPStereo
This file is the same as `JetsonInferenceRTSP`, but implements it into stereo camera. It also gives the depth of the detected object, using `Triangulation` method, and prints in on the RC screen using OpenCV, for which the CUDA frames are converted into OpenCV frames and after putting text in OpenCV frames, those are again converted into CUDA frames. 

> An attempt was made to split individual components of this file into different files to better handle and manage the scripts. The following files were made out of this script:

#### Detection.py
This script initiallizes the camera and returns required details of the detections and the video frame itself. 

#### Triangulation.py
Triangulation function to be used where Stereo Camera has to determine depth of the detected object using triangulation and disparity method

#### Commands.py
All the MavLink commands that are used till date for Object Detection and Tracking, defined for tested use case scenarios.

#### Own.py
Script estimates distance of detected object and sends over RTSP to RC screen with depth detection flags using opencv.

#### Main.py
This scripts call all the branced scripts - `Detection, Triangulation, Commands, and Own` and streams the output from these scripts using RTSP stream to the RC.

> Obsolete Files that are kept as backup are listed below:

#### AltControl.py
This script is the first implementation of altitude control depending on the object position relative to the camera feed center in vertial axis. The UAV will increase altitude if the detected object center is above the horizon of feed, and vice versa.

#### Attack.py
This script has the attack capability. The UAV will not stop to maintain a threshold safe distance, and will keep going until either the pilot takes control by changing the flight mode, or it will ram into the object. This script should not be run when a living being is being detected. For testing purpose the class ID of detected object is kept as person, but it should be changed to any non living being object. An abort feature needs to be added to this script.

## Tracking Feature

### Tracking.py
First implementation of ID assignment, ergo tracking, where IDs are assigned to the detected object following a centroid tracker algorithm (using center of bounding boxed of detections)

### Selection.py
First attempt to assign and select IDs using terminal input from SSH Host Computer. This is not implemented into the final script. It is a ground based script just to check if ID selection is correctly happening between multiple detected objects

### rtsp_touch.py
RTSP Sink Socket for receiving touch coordinates from QGC. QGC modification needs to be done in order to utilize this script, which will potentially eliminate the need of terminal for ID selection.
