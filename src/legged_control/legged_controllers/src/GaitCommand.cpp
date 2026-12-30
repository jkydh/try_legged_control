#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_legged_robot_ros/gait/ModeSequenceTemplateRos.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>

// Uses the same gait.info and transport as the original keyboard gait publisher.
class GaitCommand {
 public:
  GaitCommand(ros::NodeHandle& nh, ros::NodeHandle& privateNh) {
    std::string file;
    if (!nh.getParam("/gaitCommandFile", file)) throw std::runtime_error("Missing /gaitCommandFile");
    stance_ = ocs2::legged_robot::createModeSequenceTemplateMsg(ocs2::legged_robot::loadModeSequenceTemplate(file, "stance", false));
    trot_ = ocs2::legged_robot::createModeSequenceTemplateMsg(ocs2::legged_robot::loadModeSequenceTemplate(file, "trot", false));
    bool enableBound = false;
    privateNh.param("enable_bound", enableBound, false);
    if (enableBound) {
      bound_ = ocs2::legged_robot::createModeSequenceTemplateMsg(
          ocs2::legged_robot::loadModeSequenceTemplate(file, "bound", false));
      boundService_ = privateNh.advertiseService("set_bound", &GaitCommand::setBound, this);
      ROS_INFO("Bound service enabled: set_bound(true) selects bound; false returns to stance.");
    }
    bool enableFrontStage = false;
    privateNh.param("enable_front_stage", enableFrontStage, false);
    if (enableFrontStage) {
      frontRight_ = ocs2::legged_robot::createModeSequenceTemplateMsg(
          ocs2::legged_robot::loadModeSequenceTemplate(file, "front_right", false));
      rearLeft_ = ocs2::legged_robot::createModeSequenceTemplateMsg(
          ocs2::legged_robot::loadModeSequenceTemplate(file, "rear_left", false));
      rearRight_ = ocs2::legged_robot::createModeSequenceTemplateMsg(
          ocs2::legged_robot::loadModeSequenceTemplate(file, "rear_right", false));
      frontService_ = privateNh.advertiseService("set_front_right", &GaitCommand::setFrontRight, this);
      rearLeftService_ = privateNh.advertiseService("set_rear_left", &GaitCommand::setRearLeft, this);
      rearRightService_ = privateNh.advertiseService("set_rear_right", &GaitCommand::setRearRight, this);
    }
    publisher_ = nh.advertise<ocs2_msgs::mode_schedule>("legged_robot_mpc_mode_schedule", 1, true);
    readySubscriber_ = nh.subscribe<std_msgs::Bool>("legged_robot_mpc_ready", 1,
                                                   [this](const std_msgs::Bool::ConstPtr& msg) { ready_ = msg->data; });
    service_ = privateNh.advertiseService("set_trot", &GaitCommand::setTrot, this);
    ROS_INFO("Gait service ready: set_trot(true) selects trot; false returns to stance.");
  }

 private:
  bool setRearLeft(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    return publishStage(request, response, rearLeft_, "Rear-left");
  }
  bool setRearRight(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    return publishStage(request, response, rearRight_, "Rear-right");
  }
  bool setFrontRight(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    return publishStage(request, response, frontRight_, "Front-right");
  }
  bool publishStage(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response,
                    const ocs2_msgs::mode_schedule& stage, const std::string& name) {
    if (!request.data || !ready_ || publisher_.getNumSubscribers() == 0) {
      response.message = name + " step requires a ready controller and MPC gait receiver";
    } else {
      publisher_.publish(stage);
      response.success = true;
      response.message = name + " step queued after the MPC horizon";
    }
    return true;
  }

  bool setTrot(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    return selectGait(request, response, trot_, "trot");
  }
  bool setBound(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response) {
    return selectGait(request, response, bound_, "bound");
  }
  bool selectGait(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response,
                  const ocs2_msgs::mode_schedule& gait, const std::string& name) {
    if (request.data && !ready_) {
      response.message = "MPC/WBC is not ready; finish stand-up before requesting trot";
    } else if (publisher_.getNumSubscribers() == 0) {
      response.message = "No MPC gait receiver connected";
    } else {
      publisher_.publish(request.data ? gait : stance_);
      response.success = true;
      response.message = (request.data ? name : "stance") + " queued; applies after the current MPC horizon";
      ROS_INFO_STREAM(response.message);
    }
    return true;
  }

  bool ready_ = false;
  ocs2_msgs::mode_schedule stance_, trot_, bound_;
  ocs2_msgs::mode_schedule frontRight_;
  ocs2_msgs::mode_schedule rearLeft_, rearRight_;
  ros::Publisher publisher_;
  ros::Subscriber readySubscriber_;
  ros::ServiceServer service_;
  ros::ServiceServer boundService_;
  ros::ServiceServer frontService_;
  ros::ServiceServer rearLeftService_, rearRightService_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "legged_gait_command");
  ros::NodeHandle nh, privateNh("~");
  try {
    GaitCommand command(nh, privateNh);
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}
