# ROBOT-COMMON-PACKAGES

This repository contains custom our messages and services for use in the robots. These custom messages and services enable specialized communication between different nodes within our ROS ecosystem.

## Updating submodule: 

It is sometime required to initialize the robot-common-packages submodule, especially when working with robot-bcs. To do so, run the following command: 

`git submodule update --init`

This will initalize the submodule to the required commit. 

## Check submodule commit:

A very useful command to see if you are on the commit that you want is: 

`git submodule status`


## Create new submodule:

If you create a new repo that requires this repo as a submodule, you can run this command: 

`git submodule add git@bitbucket.org:nexus_robotics/robot-common-packages.git <path-to-submodule>`