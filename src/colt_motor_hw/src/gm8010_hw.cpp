#include <colt_motor_hw/ColtCalibration.h>
#include <colt_motor_hw/TorqueRuntimeBus.h>
#include <colt_motor_hw/TimingHistogram.h>
#include <controller_manager/controller_manager.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <hardware_interface/robot_hw.h>
#include <legged_common/hardware_interface/ContactSensorInterface.h>
#include <legged_common/hardware_interface/HybridJointInterface.h>
#include <urdf/model.h>
#include <algorithm>
#include <limits>
#include <set>

namespace {
using namespace colt_motor_hw;

class Gm8010HW : public hardware_interface::RobotHW {
 public:
  explicit Gm8010HW(ros::NodeHandle& params) {
    std::string status;
    if (!params.getParam("status", status) || status != "verified")
      throw std::runtime_error("Supply verified rotor-to-URDF calibration for this power cycle");
    const double ratio = queryGearRatio(MotorType::GO_M8010_6);
    const auto mappings = loadMappings(params, ratio);
    urdf::Model model;
    if (!model.initParam("/legged_robot_description")) throw std::runtime_error("Missing Colt model");

    RuntimeJointConfig first{mappings.front(), {}};
    FourLegRuntime::Config config{{first,first,first,first,first,first,first,first,first,first,first,first}};
    double limit;
    params.param("output_torque_limit_nm", limit, 20.);
    if (!std::isfinite(limit) || limit <= 0. || limit > 20.) throw std::runtime_error("Invalid torque limit");
    for (size_t i=0; i<names.size(); ++i) {
      const auto joint = model.getJoint(names[i]);
      if (!joint || !joint->limits) throw std::runtime_error("Missing URDF limits for " + names[i]);
      const auto& l = *joint->limits;
      config[i] = {mappings[i], {l.lower,l.upper,0.01,0.01,std::min(limit,l.effort)}, false, true};
      auto& sample = feedback_[i];
      hardware_interface::JointStateHandle state(names[i], &sample.state.q, &sample.state.dq, &sample.torque);
      states_.registerHandle(state);
      auto& c = commands_[i];
      hybrid_.registerHandle(legged::HybridJointHandle(state,&c.qDes,&c.dqDes,&c.kp,&c.kd,&c.feedforward));
    }
    registerInterface(&states_);
    registerInterface(&hybrid_);
    // The controller consumes the H30 topic and its internal gait schedule.
    registerInterface(&imu_);
    registerInterface(&contacts_);

    std::vector<std::string> ports;
    if (!params.getParam("ports", ports) || ports.size()!=4 ||
        std::set<std::string>(ports.begin(),ports.end()).size()!=4)
      throw std::runtime_error("Expected four distinct serial ports in LF,LH,RF,RH order");
    FourLegRuntime::BusArray buses;
    for (size_t leg=0; leg<ports.size(); ++leg) {
      std::array<int,3> legIds{{ids[3*leg],ids[3*leg+1],ids[3*leg+2]}};
      buses[leg].reset(new TorqueRuntimeBus(std::unique_ptr<SdkTransport>(new SdkSerialTransport(ports[leg].c_str())),
                                           legIds,ratio,limit,true));
    }
    FourLegRuntime::EnableMask enabled;
    enabled.fill(true);
    runtime_.reset(new FourLegRuntime(config,std::move(buses),std::chrono::microseconds(2000),
                                      std::chrono::milliseconds(30),enabled));
  }

  void run(ros::NodeHandle& nh) {
    controller_manager::ControllerManager manager(this,nh);
    ros::AsyncSpinner spinner(2);
    spinner.start();
    try {
      runControlLoop(manager);
    } catch (const std::exception& error) {
      // No more manager.update() calls will run. Wake any load/switch service
      // waiting for the next tick before the spinner destructor joins it.
      ROS_FATAL_STREAM("GM8010 control loop stopped: " << error.what());
      runtime_->stop();
      const auto acks = runtime_->stopAcknowledgements();
      std::string brakes;
      for (bool ack : acks) brakes += ack ? '1' : '0';
      ROS_ERROR_STREAM("Final BRAKE acknowledgements (LF,LH,RF,RH): " << brakes);
      ros::shutdown();
      throw;
    }
  }

 private:
  std::string feedbackFailure() const {
    const auto reason = runtime_->faultReason();
    const std::string latched = reason.empty() ? "no_worker_fault_latched" : "latched_reason=" + reason;
    const std::string timing = " current_snapshot=" + runtime_->currentTimingDetails();
    const int failed = runtime_->failedExchangeIndex();
    if (failed >= 0)
      return "Invalid motor exchange: " + names[failed] + " ID=" + std::to_string(ids[failed]) + " " + latched + timing;
    std::array<Clock::time_point,12> stamps;
    const auto samples = runtime_->snapshot(&stamps);
    for (size_t i=0; i<samples.size(); ++i)
      if (!samples[i].received) return "Missing feedback: " + names[i] + " ID=" + std::to_string(ids[i]) + " " + latched + timing;
    const size_t i = std::min_element(stamps.begin(),stamps.end()) - stamps.begin();
    const double ageMs = std::chrono::duration<double,std::milli>(Clock::now()-stamps[i]).count();
    return "Feedback/watchdog fault; oldest sample " + names[i] + " age_ms=" + std::to_string(ageMs) + " " + latched + timing;
  }

  void runControlLoop(controller_manager::ControllerManager& manager) {
    runtime_->start();
    auto last = Clock::now();
    while (ros::ok() && !runtime_->feedbackFresh()) {
      if (runtime_->faulted() || Clock::now()-last > std::chrono::seconds(2))
        throw std::runtime_error(feedbackFailure());
      ros::WallDuration(0.001).sleep();
    }
    last = Clock::now();
    auto next = last;
    auto report = last;
    if (ros::ok()) ROS_INFO("Received fresh BRAKE feedback from all 12 motors; starting controller updates.");
    auto previous = runtime_->exchanges();
    unsigned cycles=0;
    double maxGap=0., maxMotorSkew=0., lastManagerMs=0.;
    TimingHistogram controlPeriods, managerDurations;
    while (ros::ok()) {
      const auto now = Clock::now();
      const double dt = std::chrono::duration<double>(now-last).count();
      last = now;
      controlPeriods.add(dt*1000.);
      if (runtime_->faulted() || !runtime_->feedbackFresh())
        throw std::runtime_error(feedbackFailure() + " control_period_ms=" + std::to_string(dt*1000.) +
                                 " previous_manager_update_ms=" + std::to_string(lastManagerMs) +
                                 " window_control_p99_ms_upper=" + std::to_string(controlPeriods.percentile(0.99)) +
                                 " window_manager_p99_ms_upper=" + std::to_string(managerDurations.percentile(0.99)) +
                                 " window_max_control_gap_ms=" + std::to_string(maxGap*1000.) +
                                 " window_max_rx_skew_ms=" + std::to_string(maxMotorSkew*1000.));
      std::array<Clock::time_point,12> stamps;
      feedback_ = runtime_->snapshot(&stamps);
      const auto bounds = std::minmax_element(stamps.begin(),stamps.end());
      maxMotorSkew = std::max(maxMotorSkew, std::chrono::duration<double>(*bounds.second-*bounds.first).count());
      commands_ = {};  // Only controllers updated this tick may request FOC.
      const auto managerStart = Clock::now();
      manager.update(ros::Time::now(),ros::Duration(dt));
      lastManagerMs = std::chrono::duration<double,std::milli>(Clock::now()-managerStart).count();
      managerDurations.add(lastManagerMs);
      bool active=false;
      for (const auto& c : commands_) {
        if (!std::isfinite(c.qDes) || !std::isfinite(c.dqDes) || !std::isfinite(c.kp) ||
            !std::isfinite(c.kd) || !std::isfinite(c.feedforward)) throw std::runtime_error("Invalid hybrid command");
        active |= c.kp!=0. || c.kd!=0. || c.feedforward!=0.;
      }
      if (active) {
        runtime_->setCommands(commands_);
        if (!runtime_->armed() && !runtime_->armForHybridControl())
          throw std::runtime_error("Hybrid arm rejected: " + runtime_->armRejectionReason());
      } else {
        runtime_->disarm();
      }
      ++cycles;
      maxGap=std::max(maxGap,dt);
      const double elapsed=std::chrono::duration<double>(now-report).count();
      if (elapsed>=5.) {
        auto counts=runtime_->exchanges();
        double slowest=std::numeric_limits<double>::infinity();
        for (size_t i=0; i<counts.size(); ++i) slowest=std::min(slowest,(counts[i]-previous[i])/elapsed);
        ROS_INFO_STREAM("control_hz=" << cycles/elapsed << " slowest_motor_valid_hz=" << slowest
                        << " max_control_gap_ms=" << maxGap*1000.
                        << " max_motor_rx_skew_ms=" << maxMotorSkew*1000.
                        << " control_p95_ms_upper=" << controlPeriods.percentile(0.95)
                        << " control_p99_ms_upper=" << controlPeriods.percentile(0.99)
                        << " manager_p99_ms_upper=" << managerDurations.percentile(0.99)
                        << " timing_overflow_count=" << controlPeriods.overflow() + managerDurations.overflow());
        previous=counts; report=now; cycles=0; maxGap=maxMotorSkew=0.;
        controlPeriods.reset(); managerDurations.reset();
      }
      next += std::chrono::milliseconds(2);
      next = std::max(next,Clock::now());
      std::this_thread::sleep_until(next);
    }
    runtime_->stop();
  }

  hardware_interface::JointStateInterface states_;
  legged::HybridJointInterface hybrid_;
  hardware_interface::ImuSensorInterface imu_;
  legged::ContactSensorInterface contacts_;
  FourLegRuntime::Inputs feedback_{};
  FourLegRuntime::Commands commands_{};
  std::unique_ptr<FourLegRuntime> runtime_;
};
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_gm8010_hw");
  try {
    ros::NodeHandle nh,params("~");
    Gm8010HW hw(params);
    hw.run(nh);
  } catch (const std::exception& e) {
    ROS_FATAL_STREAM("GM8010 hardware stopped: " << e.what());
    return 1;
  }
}
