#include "uwui/ui_client.hpp"
#include "nexus_action_service_definition/writePLCRegister.h"
#include "std_msgs/String.h"
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <numeric>

UIClient::UIClient(ros::NodeHandle &nh) {
  ui_feedback = std::make_unique<UIFeedback>(nh);
  _pause_sub = nh.subscribe("navigation/client/pause", 1,
                            &UIClient::pause_request, this);
  _start_task_sub =
      nh.subscribe("navigation/client/start", 1, &UIClient::start_task, this);
  _stop_sub =
      nh.subscribe("navigation/client/stop", 1, &UIClient::stop_request, this);
  feedback_sub = nh.subscribe("/nexus/navigation/internal/feedback", 1,
                              &UIClient::feedback_cb, this);
  _close_gripper_sub = nh.subscribe("/nexus/navigation/client/gripper/close", 1,
                                    &UIClient::close_gripper_request, this);
  _open_gripper_sub = nh.subscribe("/nexus/navigation/client/gripper/open", 1,
                                   &UIClient::open_gripper_request, this);
  ping_client = std::make_unique<EchoClient>(nh, "/nexus/navigation/ping",
                                             "/nexus/backend/ping");

  _nav_offset_sub = nh.subscribe("/nexus/navigation/client/offset", 1, &UIClient::offset_request, this);
  _write_to_plc_client =
      nh.serviceClient<nexus_action_service_definition::writePLCRegister>(
          "write_plc_register");
  _write_to_plc_client.waitForExistence();

  _navigation_pause_client =
      nh.serviceClient<nexus_waypoint_follow::pause>("navigation/pause");
  _navigation_pause_client.waitForExistence();

  _navigation_action_client = std::make_unique<actionlib::SimpleActionClient<
      nexus_waypoint_follow::navigation_taskAction>>("navigation/action", true);
  _navigation_action_client->waitForServer();

  ROS_INFO("GOOD TO GO WITH WAYPOINTFOLLOW WEB CLIENT");
}
UIClient::~UIClient() {}
void UIClient::offset_request(const std_msgs::Float32ConstPtr &msg){
    dynamic_reconfigure::DoubleParameter d_value;
    double data = std::clamp(msg->data, -0.3f, 0.3f);
    d_value.name = "navigation_offset";
    d_value.value = data;
    dynamic_reconfigure::Reconfigure req;
    req.request.config.doubles.push_back(d_value);
    ros::service::call("/nexus/pathmanager/navigation/set_parameters", req.request, req.response);
}

void UIClient::close_gripper_request(const std_msgs::StringConstPtr &msg) {
  std::cout << "Requesting to close the gripper at : " << msg->data
            << std::endl;
  int reg = msg->data == "mid"     ? MID_GRIPPER_REG
            : msg->data == "left"  ? LEFT_GRIPPER_REG
            : msg->data == "right" ? RIGHT_GRIPPER_REG
                                   : -1;
  if (reg == -1)
    return;
  nexus_action_service_definition::writePLCRegister srv_req;
  srv_req.request.reg = reg;
  srv_req.request.value = 1;
  _write_to_plc_client.call(srv_req);
}
void UIClient::open_gripper_request(const std_msgs::StringConstPtr &msg) {
  std::cout << "Requesting to open the gripper at : " << msg->data << std::endl;
  int reg = msg->data == "mid"     ? MID_GRIPPER_REG
            : msg->data == "left"  ? LEFT_GRIPPER_REG
            : msg->data == "right" ? RIGHT_GRIPPER_REG
                                   : -1;
  if (reg == -1)
    return;
  nexus_action_service_definition::writePLCRegister srv_req;
  srv_req.request.reg = reg;
  srv_req.request.value = 0;
  _write_to_plc_client.call(srv_req);
}

void UIClient::pause_request(const std_msgs::BoolConstPtr &msg) {
  nexus_waypoint_follow::pause srv;
  srv.request.pause = msg->data;
  _navigation_pause_client.call(srv);
}

void UIClient::start_task(const geographic_msgs::GeographicMapConstPtr &msg) {
  std::vector<int> task;
  ROS_INFO("NEW MAP");
  auto state = this->_navigation_action_client->getState();

  ROS_INFO_STREAM("Action server STATE :" << state.toString());
  if (state != actionlib::SimpleClientGoalState::StateEnum::LOST) {
    this->_navigation_action_client->cancelGoal();
  }

  bool exit = false;
  bool backward = false;
  int extension_distance = 0;
  for (auto &p : msg->props) {
    if (p.key == "extension_distance") {
      extension_distance = std::stoi(p.value);
    } else if (p.key == "id") {
      ui_feedback->set_map_name(p.value);
    } else if (p.key == "exit") {
      exit = (p.value == "true") || (p.value == "True");
    } else if (p.key == "backward") {
      backward = (p.value == "true") || (p.value == "True");
    } else {
      task.push_back(std::stoi(p.value));
    }
  }

  nexus_waypoint_follow::navigation_taskGoal goal;
  goal.exit_reverse = exit && backward;
  goal.stop_after_this_row = exit && !backward;

  std::vector<nav_msgs::Path> map;
  nav_msgs::Path path;
  map.push_back(path);
  int current_row = 0;
  int pose_row = 0;
  for (auto &p : msg->points) {
    geometry_msgs::PoseStamped pose;
    for (auto &prop : p.props) {
      if (prop.key == "n") {
        pose.pose.position.x = std::stod(prop.value);
      } else if (prop.key == "e") {
        pose.pose.position.y = std::stod(prop.value);
      } else if (prop.key == "row") {
        pose_row = std::stoi(prop.value);
      }
    }
    if (pose_row > current_row) {
      nav_msgs::Path path;
      map.push_back(path);
      current_row = pose_row;
    }
    map[current_row].poses.push_back(pose);
  }

  ui_feedback->set_task(task);
  goal.extension_distance = extension_distance;
  goal.paths = map;
  goal.id_rows = task;

  _navigation_action_client->sendGoal(goal);
}

void UIClient::stop_request(const std_msgs::EmptyConstPtr &msg) {
  this->_navigation_action_client->cancelGoal();
}

void UIClient::feedback_cb(
    const nexus_waypoint_follow::FeedbackDataConstPtr &msg) {
  ui_feedback->publish(msg);
  ping_client->send_echo();
  if (!ping_client->ping_source_available()) {
    nexus_waypoint_follow::pause srv;
    srv.request.pause = true;
    _navigation_pause_client.call(srv);
  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "navigation_client");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  UIClient ui_client(nh);

  ros::spin();
  return 0;
}
