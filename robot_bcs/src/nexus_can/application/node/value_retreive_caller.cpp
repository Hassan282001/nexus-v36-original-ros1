#include <ros/ros.h>
#include <nexus_action_service_definition/retreiveValue.h>
#include <thread>
#include <chrono>

/*
example:
rosrun nexus_can kacanopen_application_value_retreive_caller retreive_value:=/nexus/retreive_value_rcs 8 position_actual_value
*/

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "retreive_caller");
    ros::NodeHandle nh, pnh;

    if (argc < 4)
        return 0;

    uint8_t nodeid = uint8_t(atof(argv[1]));
    std::string name = std::string(argv[2]);
    std::string busname = std::string(argv[3]);

    ros::ServiceClient retreive_client;

    if (busname == "canfast")
    {
        std::cout << "/nexus/retreive_value_rcs" << '\n';
        retreive_client = nh.serviceClient<nexus_action_service_definition::retreiveValue>("/nexus/retreive_value_rcs");
    }
    else
    {
        std::cout << "/nexus/retreive_value_bcs" << '\n';
        retreive_client = nh.serviceClient<nexus_action_service_definition::retreiveValue>("/nexus/retreive_value_bcs");
    }

    ros::Rate r(5);

    while (ros::ok())
    {
        nexus_action_service_definition::retreiveValueRequest req;
        nexus_action_service_definition::retreiveValueResponse resp;

        req.node_id = nodeid;
        req.name = name;
        if (busname == "canfast")
        {
            req.controller = "AMC";
        }

        retreive_client.call(req, resp);

        if (!resp.res)
        {
            ROS_ERROR("error on retreival");
        }
        else
        {
            ROS_INFO_STREAM(std::fixed << resp.val);
        }

        r.sleep();
    }
}
