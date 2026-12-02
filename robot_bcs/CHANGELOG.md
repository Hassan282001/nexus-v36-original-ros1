# Changelog

Release highlights:

* Updated restricted work area to be per arm restriction
* Changed PLC read/write timeout from 0.5 to 10 seconds
* Read AMC voltage and current at 10hz via SDO
* Bugfix: restart robot from state disabled to standby

teleop:

* switch between 4-wheel steering (default) and car steering with `s` key
* improved reset all speeds to default with `r` key functionality
* min/max limits for all speeds
* increase linear and angular speeds by fixed amount (0.05) instead of percentage

tf:

* Implement length now configurable from configurator

---

## 2.21.0

Release highlights:

* Measurements input now using a more compact version
* Stage 1 projection, based on timestamp, is done in weed assigner. Weeds that are projected into the working area are passed to the controller. This increases reactivity and throughput.
* Removed SLAM Purge when resuming after a pause
* Added dynamic reconfigure for radius filter inside/outside
* Updated v32 TF (dropped 3cm in Z direction)
* Removed some AMC information that are irrelevant to the drive faulting, so that it is more clear whats up in the PLC
* Edge case bugfix for grid sampler

** NOTE: requires ml-aaeon-boxer:3.3.0 **

## 2.20.0
Release highlights:

* Added ros-noetic-rosbridge-server for use with telephone
* Allows extrapolation of bed heights between past min and max scanned values
* Updated v32 left delta TF tree
* Fixed purging of landmarks issue where would have landmarks from a higher bed frame, causing frequent dislodgment
* Fix to allow pulling weeds close to crops or far from crop by a certain threshold (disabled by default)
* Added support for restricting the work area
* Updated home values of v35 mid delta

---

## 2.19.0
Release highlights:

* Added config option to activate lidar on boot
* Improved CPU Usage of kcanopen_application_ros_frontend_node
* Stage 1 projection, based on timestamp, is done in weed assigner. Weeds that are projected into the working area are passed to the controller. This increases reactivity and throughput.
* Hotfix for simple logic error in the return value of the function for the state GO_TO_REST

---

## 2.18.0
Release highlights:

* Grid Sampler: improve projection of targets for greater accuracy (disabled by default)
* Radius Calibration: enables dynamic adjustments to radius parameter used to compute /nexus/four_wheel/odom (disabled by default)

---

## 2.17.5
Release highlights:

* Set default `crop_slam` argument to True
* Fix initialization for teleop in auto mode
* AMC Fault when target position exceeds lower/upper limits
* Prioritize the closest picking target and the furthest back picking target
* Gripper feedback errors to warnings (class 2)
* Pneumatic pressure low errors to critical (class 3)
* Push deployment spec to staging database on rc tag format

---

## 2.17.4
Release highlights:

* Waypoint follow now publish the id of the row it just completed
* Moved useful launch files from nexus_rqt_viz package to proper package and removed nexus_rqt_viz

---

## 2.17.3
Release highlights:

* Set default `projection_time` value during weeding to 0.09s

---

## 2.17.2
Release highlights:

* Print SEVCON Operation mode in start_mobility screen (# of wheels being used)
* Fix issues where setting slow speed before fast speed would cause a disconnect with dynamic reconfig
* Exit in reverse now use linear_speed instead of slow/fast speed
* Added source info to logs so we have a better idea where the log came from
* Expose the navigation offset in the navigation client

---

## 2.17.1
Release highlights:

* Added wheel feedback topic to diagnostics
* Diagnostics now show the hz of the pausing topic
* Increased the max speed limit of the velocity manager from 0.4 to 1.0 m/s
* Fix dynamic reconfig limit number for safety zone
* Flags to control gripper transform (when punching without grippers installed)
* SEVCON velocity and rotation feedback topics publishing rate adjusted (joint-states)
* Set limit protections for the deltas
* Three wheel driving option available
* Disable position following error
* Changed strategy for opening grippers + exposed `time_open_gripper_offset` param to dynamic reconfigure and launch file
* Thinning and weeding support

---

## 2.17.0
Release highlights:

* Expose the use_gripper variable
* Expose x and y offset for the gripper
* Can now call a service in ui_client to close and open the gripper
* Diagnostics does NOT look for heartbeats for deltas that are disabled (set_delta_activity service fixed)

---

## 2.16.4
Release highlights:

* Cleanup of trajectory caller (single and loop)
* Blowers are now selectable when launching trajectory caller (random arm movement). Defaults to false.
* Increase the default width of the navigation safety zone
* Increased timeout in waitForTransform calls to avoid tf timing issue

---

## 2.16.3
Release highlights:

* Add the possibility to have a timer to diagnostics topic before pausing on low hz
* General simplification of nexus_diagnostics code
* Add test to nexus_diagnostics
* Now sending the map with the task to navigation
* Remove support to the GUI

---

## 2.16.2
Release highlights:

* Changed default projection time value to 0.05 (from 0.03) as slomo test revealed better performance

---

## 2.16.1 (2024-02-07)
Release highlights:

* Can now inhibit the /nexus/is_over_crop topic from ever be true using the uwui
* Can now purge the slam from the uwui using the weeding button

---

## 2.16.0 (2024-01-30)
Release highlights:

* Fixed arms not attempting picks (iterator not incremented)
* Allows interpolation of bed heights between min and maximum scanned values
* Slam and arms processes subscribe to weeding state on startup and unpause if in crop row mode
* Exposed some parameters to RQT related to gripper motion (projection time and time gripper offset)
* Moved weeding manager functionality to frame height height package
* Topic /nexus/weeding_manager_state (String) is changed to /nexus/weeding_state (Bool)

---

## 2.15.0 (2024-01-18)
Release highlights:

* Updated robot-common-packages.
* Removed unused references to camera name in slam.
* Removed unused references to drop coordinate.
* Moved from subtree to submodules.
* Updated pipeline to automatically initalize submodule.

---

## 2.14.6 (2024-01-17)
Release highlights:

* Push deployment spec to production OR test database depending of tag format
* Current to LINAK limited to 10 A
* Send error when LINAK position is lost
* Ignore rotation nodes (4, 8, 12)
* Reduce navigation offset limits to +-30 cm

---

## 2.14.5 (2024-01-09)
Release highlights:

* Publishing the current as reported by LINAK controllers
* Setting limits of Delta Axis to -35.5 degree → 85 degree, as per Codian Mechanical Manual
* Fine tuned velocity tracking time
* Fine tuned blower time
* Decreased trajectory resolution by one to write entire trajectory to controller within allowable buffer space

---

## 2.14.4 (2023-12-19)
Release highlights:

* Add a navigation segment publisher
* Perform wall collision check on all grippers that are active

---

## 2.14.3 (2023-12-08)
Release highlights:

* Removed git add safe dir from deployment

---

## 2.14.2 (2023-12-08)
Release highlights:

* Only reset angular speed to default for on-the-spot-turning if the robot is inside
* Old lidars now subscribe to rostopic instead of reading PLC register

---

## 2.14.1 (2023-12-04)
Release highlights:

* Rest position fixed to original value (-0.58)

---

## 2.14.0 (2023-11-28)
Release highlights:

* Renamed can bus interfaces to more descriptive names (canfast, canslow)
* Fix the excessive spamming of `waypoint_follow_input_vel` topic

**Note: requires robot-utilities >= 2.9.0**

---

## 2.13.4 (2023-11-22)
Release highlights:

* Limit on the spot turning to 0.05 m/s
* 'r' resets the speed to default when it's higher than its default

---

## 2.13.3 (2023-11-22)
Release highlights:

* Replaced `using_cam_<left/mid/right>` with `using_delta_<left/mid/right>`
* Raise bed frame when exiting over_crop state and teleoping
* Increased default navigation linear speed

---

## 2.13.2 (2023-11-21)
Release highlights:

* Press 'space' to trigger an emergency stop in teleop

---

## 2.13.1 (2023-11-16)
Release highlights:

* Fixed rtabmap dependency for slam screen
* Added auto restart of socat
* Added logging for socat
* Changed SLAM object ID from int16 to uint32 so that we never get an overflow for the IDs
* Change the ping frequency threshold
* Fix issues where zone check couldn't be unpaused
* Increase the slow speed minimum speed
* Removed wall collision check in inverse kinematics
* Input Uncertainty based on image coordinates taken into account

---

## 2.13.0 (2023-11-01)
Release highlights:

* Integration of the new uwui to the navigation
* Fix the gradient condition of completing a segment in navigation
* Remove the orientation tolerance outside of crop row
* Added go_up_height_z to dynamic reconfigure

**Note : Breaking change with robot-operator-gui 2.7.1**
**Note : Breaking change with robot-utilities 2.7.1**

---

## 2.12.0 (2023-10-25)
Release highlights:

* Changed file permissions to 775
* Added git add safe directory to bash files
* Auto start now includes height linaks
* Added script to raise the bed frame to its max height
* Distinction between working area violation, wall violation (no go zone), and kinematic error (logs now occur in `arms` screen)
  
---

## 2.11.0 (2023-10-17)
Release highlights:

* Publish light state (boolean)

---

## 2.10.3 (2023-10-12)
Release highlights:

* Updated and patched sick_scan_xd to work with the updated cs core/build image
* Fix for trajectory caller loop

---

## 2.10.2 (2023-10-03)
Release highlights:

* Fixed teleop stack launch file name (plc service)
* Fixed Portainer API endpoint seach by name
* Added more logging to Waypoint follow
* Send trajectory caller commands with 'y' instead of 'g'
* Drop along feature supported, with dropping and blowing supported (not set by default)
* Better AMC Fault logging

---

## 2.10.1 (2023-09-26)
Release highlights:

* Waypoint follow return expected state base on task
* Implement safety zone logic for navigation
* Enable zone check's now set to true by default
* Move estop service to std_srvs instead of custom srv
* Rotation of the Gripper Possible after startup.

notes: 
The gripper_target parameter is an absolute value (+/-), taken with respect to the position of the gripper after startup.
Current limits are +/- 67.5 degrees, giving more range than is ever needed.
One must NOT rotate the grippers WITHOUT SEEING the grippers, in case the pneumatic hoses are in the way. They must not be twisted.

---

## 2.10.0 (2023-09-22)
Release highlights:

* Added deployment config for use with new deployment tools

---

## 2.9.2 (2023-09-20)
Release highlights:

* Add state flag in navigation to pause, prevent the spaming of pause server
* Added Unassociated landmark publisher.
* Simplified landmark publishing in SLAM.
* Made use_rviz false by default, which is correct and saves compute.
* Fixed collision avoidance bug
* Use 12 cores when cleaning and compiling project

--- 

## 2.9.1 (2023-09-12)
Release highlights:

* Prioritize back of working area when picking weeds
* Add front and back gps position to gps_2d

--- 

## 2.9.0 (2023-08-29)
Release highlights:

* waypoint_follow returns the closest row point to the robot (start or end point) upon visualizing
* waypoint_follow now accurately returns the closest crop row and crop row point without needing all the rows to be selected
* path_data_signal now returns the robot's next drive state (the one it would have if the user started the nav) when the user visualizes the crop field in the GUI
* This version is NOT COMPATIBLE with robot-operator-gui tags < 2.5.0
* Reorganise pathmanager dynamic reconfig
* Remove the need of reverse map
* Auto detection of rows
* Remove navigation states
* Decouple the GUI with waypointfollow

--- 

## 2.8.5 (2023-08-23)
Release highlights:

* Properly reset the dynamic reconfig UI on offset reset
* Fix offset on reverse driving

---

## 2.8.4 (2023-08-23)
Release highlights:

* Home deltas and open grippers on shutdown
* Added common nexus services and messages as a subtree
* Removed nanoflann library artifact as it’s built in the cs base image

---

## 2.8.3 (2023-08-16)
Release highlights:

* Facilitate Class 2 error bypassing
* Remove offset reset in waypoint follow

---

## 2.8.2 (2023-08-10)
Release highlights:

* Reduce/prevent dropping of deltas during shutdown of robot. 

---

## 2.8.1 (2023-08-08)
Release highlights:

* Added timeout to wait for shutdown robot service (5 seconds)
* Filtering by radius such that only weeds within a certain radius of a crop are considered
* Removed edge case that could lead to crop trampling at the edge of rows
* Fixed issue where the robot would become a beyblade (infinite rotation during alignment)
* Added launch file for recording topics necessary for metric automation

---

## 2.8.0 (2023-08-01)
Release highlights:

* BCS now returns whether the robot is closest to the rows' start or end points when visualizing crop field
* PLC Screen now shows when digital ESTOP is used
* Added sleep in precharge loop to reduce CAN Bus traffic, potentially helping with errors on precharge
* The GUI will now show the current crop row as next crop row if it is already in the row
* NOT BACKWARDS COMPATIBLE with operator-gui < 2.4.0

---

## 2.7.2 (2023-07-27)
Release highlights:

* Created a new publisher for the navigation offset
* weed only set to true by default in test_onestep_controller.launch
* Added Dynamic reconfigure for hardcoded offsets for gripper offsets
* Added joint_states to diagnostics config

---

## 2.7.1 (2023-07-17)
Release highlights:

* Bugfix : Wheel transition logic
  * Will unset onspot position when pressing forward while setting onspot position
  * Will set onspot position when pressing rotation while unsetting onspot position
* Reset pid when the wheel are done transitionning state
* Improve alignement logic
* Teleop will now use the 4 wheel steering instead of the car-steering
* PLC error logging improvements
  * Report only first error in PLC screen
  * Log error summary, technical error message and recommended actions
  * Ignore emergency height LINAK errors during operations
* Changed the RCS container so it can execute CanBus reset
  * Note: Hardware Team indicates no risks
* Separated/removed weeding statistics node
* Fixed a bug that caused the robot to not stop moving when the speed was changed

---

## 2.7.0 (2023-07-11)
Release highlights:

* Calculate and return the index of the next crop row to weed when visualizing the crop rows
* Stopped waypoint_follow dashboard from spamming the GUI

---

## 2.6.0 (2023-06-28)
Release highlights:

* Change the steering methode to a car steering
* Auto-navigation using the car steering
* Updated tf_tree to include a front and back footprint
* Add a odometry publisher for front and back footprint

* Teleop is not working well with those changes

---

## 2.5.2 (2023-06-27)
Release highlights:

* Fixed the exit crop row feature in reverse navigation
* Fixed the handling of missing odometry in waypoint follow
* Fixed exit crop row using an offset
* Rearchitectured error monitoring and logging

---

## 2.5.1 (2023-06-20)
Release highlights:

* Updated TF trees so that every robot has the base_footprint at the ground level
* Disabled lidars, zone check and path tolerance check by default 
* Formatted all the cpp files using vscode directly
* Normalized the indent to 4 spaces

---

## 2.5.0 (2023-06-13)
Release highlights:

* Complete CAN architechture change
* Created a new publisher for the I error (PID)
* Fixed the weeding_statistics publisher (pull_attempts and weeds_seen)
* Reduced time for shutdown procedure

---

## 2.4.1 (2023-06-06)
Release highlights:

* Allow option to turn on lights when `auto_start` mode is selected (for Portainer stacks)
* Desired path published at a rate of 0.1Hz (every 10 seconds)
* Reduced publication rate of RTK Status

---

## 2.4.0 (2023-05-24)
Release highlights:

* Added ability to set dynamically reconfigurable offset in navigation
* Improved the PID calulation
* Implemented a way to handle the roll of the robot affecting the position (Default : off, Not tested)
* Fixed diagnostics logs when a new source causes robot to pause/unpause

---

## 2.3.2 (2023-05-23)
Release highlights:

* Node to handle proper shutdown sequence with timeout
* Ignore teleop case sensitivity (always lowercase)

---

## 2.3.1 (2023-05-18)
Release highlights:

* Fixed old lidar code not disabling when reconfigure requests disable

---

## 2.3.0 (2023-05-17)
Release highlights:

* Fixed auto-navigation bugs
* PLC State published at a rate of 0.1Hz (every 10 seconds)
* RTK Status (position + RTK) published

---

## 2.2.1 (2023-05-05)
Release highlights:

* Added dynamic reconfigure to lidar to be able to ignore triggers when needed

---

## 2.2.0 (2023-05-01)
Release highlights:

* Proper shutdown sequence for motor groups
* Disable default zone_check for navigation 

---

## 2.1.1 (2023-04-25)
Release highlights:

* Fixed wheel mapping in launch files
* Added perpendicular path and angle to path correction 

---

## 2.1.0 (2023-04-25)
Release highlights:

* Added support for robot backend library

---

## 2.0.0 (2023-04-14)
Release highlights:

* Migrated to ROS Noetic
* Added script to facilitate gripper and blower actions
* Fixed lidar crash when no points were within the lidars view range
* Fixed bug in sick lidar node in which lidar config set by SOPAS was reset

---

## 1.3.7 (2023-03-22)
Release highlights:

* Halt and kill services fixed
* Improved error reporting for AMC and SEVCON devices
* Acceptable encoder health window can be set via launch file
* Improved toggling of encoder health read threads
* Tf tree for v31 updated
* Automatic exclusion of low encoder health nodes, and disabling of corresponding deltas (unless its a rotation node, in which case delta is not disabled)
* Addition of delta setter package that holds information about which delta is active or inactive (as a result of node exclusion due to encoder health)
* Slam, diagnostics, controller, weeding manager all wait for delta setter to have its information, and react accordingly to whatever delta may be disabled.

---

## 1.3.6 (2023-03-08)
Release highlights:

* Added support for pausing by lidars

---

## 1.3.5 (2023-02-21)
Release hightlights:

* Removed over croprow speed as we will now use the slow speed as base

---

## 1.3.4 (2023-02-14)
Release highlights:

* Added recording of slam input and slam output
* Exposed slam confidence count as launch parameter
* Some cleanup
* Added printout when weed is too deep in slam

---

## 1.3.3 (2023-02-14)
Release highlights:

* Publish the encoders health by default every 20 seconds (0.05 hz)

---

## 1.3.2 (2023-02-13)
Release highlights:

* Modified the PLC launch startup to take y instead of g
* Modified Class 2 error proceeding to take y instead of g as well so not to confuse operators

---

## 1.3.1 (2023-02-08)
Release highlights:

* fixed /nexus/gps/fix topic not being published

---

## 1.3.0 (2023-02-08)
Release highlights:

* Decreased iteration time of slam
* Processing weeds and crops in separate slam filters
* Dynamic reconfigure for velocity manager
* Decreased time for working area check
* Diagnostics pauser aware of disabled deltas
* Dynamic velocity set to True by default

---

## 1.2.11 (2023-01-24)
Release highlights:

* Fixed Height Linaks on V35

---

## 1.2.10 (2023-01-23)
Release highlights:

* Simplified the exclusions malfunctioning AMC nodes
* Dynamic speed is set to be True by default and is exposed in rqt_reconfigure

---

## 1.2.9 (2022-12-20)
Release highlights:

* Added the dynamic velocity feature

---

## 1.2.8 (2022-11-25)
Release highlights:

* Upgraded to the multi-class error scheme. This means that some errors won't prevent the robot from moving.

---

## 1.2.7 (2022-11-18)
Release highlights:

* Added a script used in portainer that will stop the robot if it hasn't moved in 1 hour

---

## 1.2.6 (2022-10-17)
Release highlights:

* Added a few scripts that are necessary to prevent certain portainer stacks to start if someone else is already controlling the robot

---

## 1.2.5 (2022-10-05)
Release highlights:

* Added bash script to source and start the teleop script

---

## 1.2.4 (2022-09-27)
Release highlights:

* Adding a flag to ignore LIDAR
* By default is set to TRUE due to the fact that not all robots have LIDAR

---

## 1.2.3 (2022-09-23)
Release highlights:

* error logging improvements
* ability to read and publish AMC encoder health information (related to feedback_sensor_error)

Features:

* The PLC screen should show the errors that prevented the robot from initializing correctly, AND the errors that send the robot
to ST_SOFTWARE_ERROR state. We should not have to go to bcs and rcs screens to see what went wrong.
* The AMC encoders are read by a thread for each AMC node. The threads are not launched by default.
A dynamic reconfigure server is used to control which are launched, and the rate at which they are published.

---

## 1.2.1 (2022-09-14)
Release highlights:

* Adds the install of screen in the image 

---

## 1.2.0 (2022-09-31)
Release highlights:

* Adds the capability of retrieving current information from the AMC nodes. The flag to enable this is retrieve_current_data in the rcs-v3-4.launch . Currently, only the V34 AMC controllers are broadcasting current information. To enable the other robots, we would need to connect to them with driveware (wired connection).
* Fixes the problem of initializing the LINAK steering and height separately (problem only happening in v35)
* Modifies the movement scripts for the delta so that all 3 are launched at the same time, as well as some important parameters being exposed to the launch files.

---

## 1.1.9 (2022-08-23)
Release highlights:

* Robots will now collect weeding statistics (weeds seen and pull attempts) only when weeding

---

## 1.1.8 (2022-08-15)
Release highlights:

* The bitbucket pipeline now produces docker images with tags that match the git tag
* The tag used for bcs can be set by setting `BCS_TAG` env var
* The tag used for the `cs/build` image can be set by setting `CS_BUILD_TAG` env var
* The tag used for the `cs/core` image can be set by setting `CS_CORE_TAG` env var

---

## 1.1.7 (2022-08-10)
Release highlights:

* In the event of any sevcon failing to enter operation enabled state on initialisation, the fault descriptions for every active fault are read from the device, and printed on the terminal with ROS_ERROR
* When the robot is paused, the topic weeding_state_manager is “awaiting_trigger” instead of “weeding” so this topic is more representative of what the robot is actually doing

---

## 1.1.5 (2022-08-3)
Release highlights:

* Fix correction for the separation of linak initialization

---

## 1.1.4 (2022-08-2)
Release highlights:

* Method to prevent collision issues: The go-up motion of the robot is not processed and commanded in isolation. Rather, it is concatenate with to go down motion. By framing the entire pulling motion (down and up), as a single entity, we can better guarantee that the robot will execute this full motion, without interruption at ground level. Most notably, the collision for this entire motion is checked prior to execution, rather than two checks, where if the ground-level check fails, the robot has to recover by pausing.
* Add a new topic to monitor if the robot is in over_crop mode

---

## 1.1.3 (2022-07-26)
Release highlights:

* Changes in the system diagnostics topics, compatible with ml-aaeon-boxer 2.0.1
* Arm collision avoidance fix to pause the robot

Punching tests:

Same as 1.1.0

---

## 1.1.1 (2022-07-19)
Release highlights:

* New system diagnostics tool
* Fixed V31 launch file
* Fixed pause on new lower frequency depth images
* Added checking of gps rtkfix

Punching tests:

Same as 1.1.0

---

## 1.1.0 (2022-07-14)
Release highlights:

* Navigation in 3d mode                                    
* SLAM in 2d mode
* Support to new robots (v34, v35, v36)
* Currenlty robots are weeding in Quebec and Ontario using this release

Features:

* Lots of commits with features to display here (this should not happen)

Punching tests:

* V31 at bed height 3in (Mid Only):
  * **Mean All: 8.44mm**
* V32 at bed height 6in:
  * **Mean All: 6.84mm**
* V33 at bed height 6in:
  * **Mean All: 5.94mm**
* V34 at bed height 6in:
  * **Mean All: 10.22mm**
* V35 at bed height 6in:
  * **Mean All: 8.14mm**
* V36 at bed height 3in:
  * **Mean All: 8.95mm*

---

## 1.0.0 (2022-05-13)
Release highlights:

* Z issue improvements (running robot localization in 2d mode)
* Separation of SLAM (3 SLAMs, one per delta arm)

Features:

* Combining pull trajectory and velocity tracking trajectories into single trajectory, with smooth velocity interpolation between the two 
* Calling gripper close method between Pull and Velocity tracking of trajectory mentioned in 1. This means the gripper is closed without the delta stopping 
* Returning from trajectory execution method based on encoder feedback. When a trajectory is executed, the amount of time it takes to get to the intended destination is usually greater than the amount of time specified, because of imperfect control. A certain amount of time needs to be waited after the specified time. This used to be hardcoded with the variable "wait_time_thread_pad". Now, this variable is used as the maximum time to wait, but the algorithm returns if the delta reaches the destination prior
* Removed no_optimization, and crop_consideration flags from gripper optimization
* Added final velocity specification to trajectory optimization. This means, that the final velocity of the trajectory is not neccesasrily zero, but can be specified. This feature is used in highlight 2
* Decreased computation time of trajectory optimization by bypassing pre-processing smoothing step
* Returning time elapsed in trajectory execution in trajectory action result. This is amount of the time the trajectory actually took
* Updating printing of trajectory goal
* Added forward and inverse velocity kinematics for TD4 Delta
* Grid sampler with file management. Not used in default execution
* 2d and 3d mode available in SLAM and EKF
* Gripper Optimziation integrated and tested with onestep controller. Preliminary testing done, to be tested on markers
* Weeding manager updated for separate slam architecture. Preliminary testing done, to be tested in end-to-end multi-row test

Punching tests:

* Tested in V32 at bed height 6in:
  * **Mean All: 7.45mm**
  * Mean Right: 8.89mm
  * Mean Left: 5.74mm
  * Mean Mid: 5.57mm

---

