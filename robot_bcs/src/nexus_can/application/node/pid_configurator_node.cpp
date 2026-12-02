#include "frontend/ros_frontend.h"
#include <ros/ros.h>

#include <ros/console.h>
#include <log4cxx/logger.h>

int main(int argc, char **argv)
{

   ros::init(argc, argv, "pid_configurator_set");
   ros::NodeHandle nh;
   ros::NodeHandle pnh("~");

   RosFrontEnd ff = RosFrontEnd(nh, pnh);
   ff.initialize();

   std::vector<uint8_t> pid_list;
   if (pnh.hasParam("pid_node_id_list"))
   {
      XmlRpc::XmlRpcValue my_list;
      pnh.getParam("pid_node_id_list", my_list);
      ROS_ASSERT(my_list.getType() == XmlRpc::XmlRpcValue::TypeArray);

      for (int32_t i = 0; i < my_list.size(); ++i)
      {
         ROS_ASSERT(my_list[i].getType() == XmlRpc::XmlRpcValue::TypeInt);
         pid_list.push_back((uint8_t) static_cast<int>(my_list[i]));
      }
   }

   std::thread t1([&]
                  {
   
      ROS_INFO("enabled?");
      char input;
      std::cin>>input;
      if (!(input=='y'))
      {
         return 0;
      }

      ROS_INFO("[MAIN]: Initailized front end!");
      ROS_INFO("[MAIN]: Got devices!");
      std::unique_ptr<PIDConfigurator> configurator = std::make_unique<PIDConfigurator>(nh);
      ROS_INFO("[MAIN]: Instantiated PID Configurator!");

      for (size_t i = 0; i < pid_list.size(); i++)
      {
         std::cout << "Registering node " << (unsigned)pid_list[i] << '\n';
         std::vector<uint8_t> nodes = {pid_list[i]};
         std::vector<std::shared_ptr<kaco::Device>> device = ff.get_devices(nodes);
         if (!device.size())
         {
            ROS_ERROR("Could not retreive any devices!!");
            return 0;
         }
         configurator->registerDevice(device[0]);

      }

      configurator->setupReconfigure();
      ROS_INFO("Configurator Setup!");
      ros::Rate rate(10);
      while (ros::ok())
      {
         rate.sleep();
      }

      ROS_INFO("Exiting Thread!"); });

   ros::AsyncSpinner spinner(0);
   spinner.start();
   ros::waitForShutdown();
   t1.join();

   return 0;
}