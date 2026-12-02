NexusWayPoint Follow:

nexus_waypoint_follow.launch launches following nodes:

*   polygonmanager 

    Responsible for creating a polygon with a service call to "/nexus/path_data_signal" of type "nav_msgs/Path[] paths"

    You can use "load_crop_data.py" to easily call "/nexus/path_data_signal" service providing the bag files to load data. [FYI: You will be able to visualize the actual field in RVIZ, config for that feature is availabel in GUI]

*   pathmanager

    Responsible for driving the robot around by calling the action server "/nexus/path_manager" of type "path_manager.action"
    In order to do so you can publish on topic "/nexus/path_manager/goal" with desired arguments.
    [
        driveState: "over_crop_bed_mode" or "alignment_mode"
    ]

*   robot_pause_server

    Responsible to pause auto drive by calling the action server "/nexus/pause_robot_action" of type "PauseAction.action" available in nexus_pause_control package
    In order to do so you can publish on topic "/nexus/pause_robot_action/goal" with desired arguments.

Launch integration test:
    rostest <optional: --reuse-master> nexus_waypoint_follow <filename>.test
