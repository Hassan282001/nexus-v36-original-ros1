#ifndef VERTICAL_PAD_CONFIG_
#define VERTICAL_PAD_CONFIG_
#include <ros/ros.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <tf/transform_listener.h>
#include <eigen3/Eigen/Dense>
#include <map>

class VerticalPadConfig {
public:

    void initializeVerticalPadConfigure(const std::string& key);

    VerticalPadConfig(ros::NodeHandle& pnh);
    void setVerticalPadVector();
    void setVerticalPadComponents();
    void verticalPadCallback(double v, const std::string& key);

    const double& getVerticalPadX(); 
    const double& getVerticalPadY(); 
    const double& getVerticalPadZ(); 
    
private:

    ros::NodeHandle pnh_;
    std::shared_ptr<ddynamic_reconfigure::DDynamicReconfigure> ddr_;
    
    struct VerticalPadInfo
    {
        double vertical_pad;
        double vertical_pad_x;
        double vertical_pad_y;
        double vertical_pad_z;
        Eigen::Vector3d vertical_pad_vector;  
    };

    VerticalPadInfo m_vertical_pad_info;

    std::string m_robot_name;
    bool m_use_delta_vertical_pad;
    std::string m_delta_frame_name;

    tf::TransformListener m_listener;

};

#endif