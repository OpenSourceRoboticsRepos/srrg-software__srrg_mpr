# Projective ICP

_copy the abstract here_

## Getting Started

These instructions will get you a copy of the project up and running on your local machine for development and testing purposes. 

### Prerequisites

* [srrg_cmake_modules](https://gitlab.com/srrg-software/srrg_cmake_modules) - _collection of cmake modules_
* [srrg_boss](https://gitlab.com/srrg-software/srrg_boss) - _serialization/deserialization library_
* [srrg_core](https://gitlab.com/srrg-software/srrg_core) - _core, i.e. low-level algorithms and utilities_

You can manually install these packages into a catkin workspace, **or**

#### Automatic Deps Fetch 

Assuming the project is already cloned into a catkin workspace and you have access to all `srrg` software.

Easiest way is to use `catkin deps fetch` from package `catkin_tools_fetch`:
- install `pip`: `sudo apt-get install python-pip`
- install `catkin_tools_fetch`: `sudo pip install catkin_tools_fetch`

With the `catkin_tools_fetch` from anywhere in your catkin workspace:
- `catkin deps fetch --default_url git@gitlab.com:srrg-software srrg_projective_icp`

### Installing

Clone this repo in your catkin workspace

```
git clone https://gitlab.com/srrg-software/srrg_projective_icp
```

and compile.

## Running the tests

### Test 1 - RGB-D data

1. download the TUM Dataset sequence [_fr/deskWHATEVER_](http://somewhere.com) (size GB) into a folder on your computer

2. launch a terminal in the folder and uncompress the tarball
`tar -xzvf NOME_SEQUENCE.tar.gz`

3. run the example directly in the folder
`rosrun srrg_projective_icp pdp_tracker_app -t /camera/depth/image -rgbt /camera/rgb/image_color -config 640x480 -o deskN_output.txt`

### Test 2 - RobotEye Laser data

1. download the S.Gennaro Dataset [_S-Gennaro/corridor_](http://somewhere.com) (size GB)

2. launch a terminal in the folder and uncompress the tarball
`tar -xzvf NOME_SEQUENCE.tar.gz`

3. run the example directly in the folder
`rosrun srrg_projective_icp pdp_tracker_app -t /robotEye_topic -config 720x120_spherical -o san_gennaro_output.txt`

### Test 3 - Velodyne H64 data

1. download the Kitti Dataset sequence 10 [_kitti/10_](http://somewhere.com) (size GB)

2. launch a terminal in the folder and uncompress the tarball
`tar -xzvf NOME_SEQUENCE.tar.gz`

3. run the example directly in the folder
`rosrun srrg_projective_icp pdp_tracker_app -t /velodyne_topic -config velodyne64 -o kitti_10_output.txt`

## Authors

* Bartolomeo Della Corte
* Igor Bogoslavskyi
* Cyrill Stachniss
* Giorgio Grisetti

## License

This project is licensed under the ??? License - see the ??? file for details
