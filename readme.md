# Projective ICP  #

Projective ICP tackles the problem of registering RGBD and 3D 
LaserScanner data in alternative way compared to popular 
registration approaches such as ICP. 
A key property of our approach is the ability to
performs the registration without an explicit data association
and that it works on raw range and image data streams. Color,
depth, and normal information is handled in the same way
and the registration is obtained through error minimization
in projected images.

![](http://i64.tinypic.com/dgqi4p.png "TUM dataset - Kinect")
![](http://i64.tinypic.com/3024bya.png "Kitti sequence 00 - velodyne64")

## Get the code  ##
Clone it into a catkin workspace.

## Get dependencies ##
Assuming the project is already cloned into a catkin workspace and you have access to all `srrg` software.

Easiest way is to use `catkin deps fetch` from package `catkin_tools_fetch`:
- install `pip`: `sudo apt-get install python-pip`
- install `catkin_tools_fetch`: `sudo pip install catkin_tools_fetch`

With the `catkin_tools_fetch` from anywhere in your catkin workspace:
- `catkin deps fetch --default_url git@gitlab.com:srrg-software srrg_projective_icp`

## Build the code  ##
- `catkin build srrg_projective_icp`
