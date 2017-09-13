# Projective ICP

_copy the abstract here_

## Getting Started

These instructions will get you a copy of the project up and running on your local machine for development and testing purposes. 

### Prerequisites

* [srrg_cmake_modules](https://gitlab.com/srrg-software/srrg_cmake_modules) - _collection of cmake modules_
* [srrg_boss](https://gitlab.com/srrg-software/srrg_boss) - _serialization/deserialization library_
* [srrg_core](https://gitlab.com/srrg-software/srrg_core) - _core, i.e. low-level algorithms and utilities_

You can manually install these packages into a catkin workspace, **or**

## Installation

### Automatic Deps Fetch (catkin build)

Assuming the project is already cloned into a catkin workspace and you have access to all `srrg` software.

Easiest way is to use `catkin deps fetch` from package `catkin_tools_fetch`:
- install `pip`: 
```
sudo apt-get install python-pip
```
- install `catkin_tools_fetch`: 
``` 
sudo pip install catkin_tools_fetch
```

With the `catkin_tools_fetch` from anywhere in your catkin workspace:

```
catkin deps fetch --default_url git@gitlab.com:srrg-software srrg_projective_icp
```

It will clone the required repos.

Compile.

### Manual Installing (catkin_make)

Clone the following repos in your catkin workspace

```
git clone https://gitlab.com/srrg-software/srrg_cmake_modules
git clone https://gitlab.com/srrg-software/srrg_boss
git clone https://gitlab.com/srrg-software/srrg_core
git clone https://gitlab.com/srrg-software/srrg_projective_icp
```

and compile.

## Running the tests

### Test 1 - RGB-D data

**1.** download the TUM Dataset sequence [_fr1/desk_](https://drive.google.com/open?id=0BxhfDMgREiwXM1FVSDM4d2FBVmM) (320 MB) into a folder on your computer

**2.** launch a terminal in the folder and uncompress the tarball

`tar -xzvf rgbd_dataset_freiburg1_desk.tar.gz`

**3.** run the example directly in the folder

`cd rgbd_dataset_freiburg1_desk`

`rosrun srrg_projective_icp pdp_tracker_app -t /camera/depth/image -rgbt /camera/rgb/image_color -config 640x480 -o fr1_desk_output.txt rgbd_dataset_freiburg1_desk.txt`

### Test 2 - RobotEye Laser data

**1.** download the S.Gennaro Dataset [_S-Gennaro/corridor_](https://drive.google.com/file/d/0BxhfDMgREiwXaGpwcmQzREVFYVE/view?usp=sharing) (size 3 MB)

**2.** launch a terminal in the folder and uncompress the tarball

`tar -xzvf Naples-laser-big-church-and-tunnel.tar.gz`

**3.** run the example directly in the folder

`cd Naples-laser-big-church-and-tunnel`

`rosrun srrg_projective_icp pdp_tracker_app -t robotEye_topic -use-odom -config 720x120_spherical -o san_gennaro_output.txt Naples-laser-big-church-and-tunnel_2015-12-10-09-54-26.txt`

### Test 3 - Velodyne H64 data

**1.** download the Kitti Dataset sequence 10 [_kitti/10_](https://drive.google.com/open?id=0BxhfDMgREiwXbVBLNDRkNzV2WVE) (size 82 MB)

**2.** launch a terminal in the folder and uncompress the tarball

`tar -xzvf kitti_velodyne_sequence_10.tar.gz`

**3.** run the example directly in the folder

`cd kitti_velodyne_sequence_10`

`rosrun srrg_projective_icp pdp_tracker_app -t velodyne_topic -config velodyne64 -o kitti_10_output.txt 10.txtio`

## Authors

* Bartolomeo Della Corte
* Igor Bogoslavskyi
* Cyrill Stachniss
* Giorgio Grisetti

## License and credits

This project is licensed under the FreeBSD License - see the LICENSE file for details.

The logo adapted from [Dribbble](https://dribbble.com/shots/3372412-Falling-Lasagna).
