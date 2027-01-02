//
// Created by qiayuan on 2022/6/24.
//

#pragma once

#include <controller_interface/multi_interface_controller.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <legged_common/hardware_interface/ContactSensorInterface.h>

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_core/misc/Benchmark.h>
#include <ocs2_legged_robot_ros/visualization/LeggedRobotVisualizer.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_legged_robot/gait/Gait.h>

#include <legged_estimation/StateEstimateBase.h>
#include <legged_interface/LeggedInterface.h>
#include <legged_wbc/WbcBase.h>

#include "legged_controllers/SafetyChecker.h"
#include "legged_controllers/ObservationThrottle.h"
#include "legged_controllers/RaibertSwing.h"
#include "legged_controllers/TopicImu.h"
#include "legged_controllers/visualization/LeggedSelfCollisionVisualization.h"

namespace legged {
using namespace ocs2;
using namespace legged_robot;

class LeggedController : public controller_interface::MultiInterfaceController<HybridJointInterface, hardware_interface::ImuSensorInterface,
                                                                               ContactSensorInterface> {
 public:
  LeggedController() = default;
  ~LeggedController() override;
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& controller_nh) override;
  void update(const ros::Time& time, const ros::Duration& period) override;
  void starting(const ros::Time& time) override;
  void stopping(const ros::Time& /*time*/) override {
    mpcRunning_ = false;
    standingUp_ = false;
    standDownReady_ = false;
    standDownRequested_ = false;
    standingDown_ = false;
    publishMpcReady(false);
    for (auto& joint : hybridJointHandles_) {
      joint.setCommand(0, 0, 0, 0, 0);
    }
  }

 protected:
  explicit LeggedController(bool estimationTrial) : estimationTrial_(estimationTrial) {}
  virtual void updateStateEstimation(const ros::Time& time, const ros::Duration& period);

  virtual void setupLeggedInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                    bool verbose);
  virtual void setupMpc();
  virtual void setupMrt();
  virtual void setupStateEstimate(const std::string& taskFile, bool verbose);

  // Interface
  std::shared_ptr<LeggedInterface> leggedInterface_;
  std::shared_ptr<PinocchioEndEffectorKinematics> eeKinematicsPtr_;
  std::vector<HybridJointHandle> hybridJointHandles_;
  std::vector<ContactSensorHandle> contactHandles_;
  hardware_interface::ImuSensorHandle imuSensorHandle_;
  bool useScheduledContacts_ = false;
  bool visualizationEnabled_ = true;
  int mpcPriorityOverride_ = -1;
  bool waitingForPolicy_ = false;
  double firstPolicyTime_ = 0.;
  bool useTopicImu_ = false;

  // State Estimation
  SystemObservation currentObservation_;
  vector_t measuredRbdState_;
  std::shared_ptr<StateEstimateBase> stateEstimate_;
  std::shared_ptr<CentroidalModelRbdConversions> rbdConversions_;

  // Whole Body Control
  std::shared_ptr<WbcBase> wbc_;
  std::unique_ptr<RaibertSwing> raibertSwing_;
  std::shared_ptr<SafetyChecker> safetyChecker_;

  // Nonlinear MPC
  std::shared_ptr<MPC_BASE> mpc_;
  std::shared_ptr<MPC_MRT_Interface> mpcMrtInterface_;

  // Visualization
  std::shared_ptr<LeggedRobotVisualizer> robotVisualizer_;
  std::shared_ptr<LeggedSelfCollisionVisualization> selfCollisionVisualization_;
  ros::Publisher observationPublisher_;
  ros::Publisher mpcReadyPublisher_;

 private:
  const bool estimationTrial_ = false;
  Gait trialGait_{};
  void imuCallback(const sensor_msgs::Imu::ConstPtr& message);
  realtime_tools::RealtimeBuffer<TopicImuSample> imuBuffer_;
  ros::Subscriber imuSubscriber_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::Imu>> imuUsedPublisher_;
  std::string imuFrameId_;
  double imuTimeout_ = 0.1;
  bool imuStartupFailed_ = false;
  void initializePolicy();
  void publishObservation();
  double observationPublishRate_ = 0.0;
  ObservationThrottle observationThrottle_;
  void publishMpcReady(bool ready) {
    if (mpcReadyPublisher_) {
      std_msgs::Bool message;
      message.data = ready;
      mpcReadyPublisher_.publish(message);
    }
  }
  bool updateStandup(const ros::Time& time);
  bool requestStandDown(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  void updateStandDown(const ros::Time& time);
  bool standupEnabled_ = false;
  bool standingUp_ = false;
  scalar_t standupDuration_ = 3.0, standupKp_ = 60.0, standupKd_ = 3.0;
  scalar_t standupHeight_ = 0.284;
  scalar_t standupMinimumHeight_ = 0.24;
  scalar_t jointPositionGain_ = 0.0;
  scalar_t jointVelocityGain_ = 3.0;
  scalar_t trotJointPositionGain_ = 0.0;
  scalar_t trotJointVelocityGain_ = 3.0;
  ros::Time standupStartTime_, standupReadySince_;
  scalar_t standupLongestReady_ = 0.0;
  vector_t standupStartPosition_, standupTargetPosition_;
  bool standDownEnabled_ = false, standingDown_ = false, standDownComplete_ = false;
  std::atomic_bool standDownReady_{false}, standDownRequested_{false};
  ros::ServiceServer standDownService_;
  ros::Publisher standDownStatusPublisher_;
  ros::Time standDownReadySince_, standDownStartTime_;
  scalar_t standDownDuration_ = 8.0, standDownLimitMargin_ = 0.05;
  vector_t standDownTarget_, standDownStart_, previousTorque_, previousVelocity_;
  std::thread mpcThread_;
  std::atomic_bool controllerRunning_{}, mpcRunning_{};
  benchmark::RepeatedTimer mpcTimer_;
  benchmark::RepeatedTimer wbcTimer_;
};

class TrotEstimatorTrial final : public LeggedController {
 public:
  TrotEstimatorTrial() : LeggedController(true) {}
};

class LeggedCheaterController : public LeggedController {
 protected:
  void setupStateEstimate(const std::string& taskFile, bool verbose) override;
};

}  // namespace legged
