# Projective ICP  #
This is an awesome project with projective ICP. We don't compute any
correspondences and it works. Blah-blah. Change me.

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
