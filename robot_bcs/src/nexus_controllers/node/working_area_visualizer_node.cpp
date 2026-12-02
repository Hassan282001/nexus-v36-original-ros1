#include "working_area_visualizer.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "wokring_area_visualizer");
    ros::NodeHandle nh;
    WorkingAreaVisualizer::instance()->initialize(10);

    /*
    std::string lname = "left_delta";
    tf::StampedTransform t1;
    t1.setOrigin(tf::Vector3(0.35, 0.58, 0));
    t1.setRotation(tf::Quaternion(tf::Vector3(0,0,1), 0));
    WorkingAreaVisualizer::instance()->registerDelta(lname, t1);
    */

    std::string mname = "mid_delta_base_frame";
    WorkingAreaVisualizer::instance()->registerDelta(mname);
    /*

    std::string rname = "right_delta";
    tf::StampedTransform t3;
    t3.setOrigin(tf::Vector3(0.35, -0.58, 0));
    t3.setRotation(tf::Quaternion(tf::Vector3(0,0,1), 0));
    WorkingAreaVisualizer::instance()->registerDelta(rname, t3);
    */

    ros::spin();
}