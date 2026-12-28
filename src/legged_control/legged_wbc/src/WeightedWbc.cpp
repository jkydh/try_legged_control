//
// Created by qiayuan on 22-12-23.
//

#include "legged_wbc/WeightedWbc.h"

#include <qpOASES.hpp>
#include <stdexcept>

namespace legged {

vector_t WeightedWbc::update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                             scalar_t period) {
  WbcBase::update(stateDesired, inputDesired, rbdStateMeasured, mode, period);

  // Constraints
  Task constraints = formulateConstraints();
  size_t numConstraints = constraints.b_.size() + constraints.f_.size();

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A(numConstraints, getNumDecisionVars());
  vector_t lbA(numConstraints), ubA(numConstraints);  // clang-format off
  A << constraints.a_,
       constraints.d_;

  lbA << constraints.b_,
         -qpOASES::INFTY * vector_t::Ones(constraints.f_.size());
  ubA << constraints.b_,
         constraints.f_;  // clang-format on

  // Cost
  Task weighedTask = formulateWeightedTasks(stateDesired, inputDesired, period);
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H = weighedTask.a_.transpose() * weighedTask.a_;
  vector_t g = -weighedTask.a_.transpose() * weighedTask.b_;

  // Solve
  auto qpProblem = qpOASES::QProblem(getNumDecisionVars(), numConstraints);
  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_LOW;
  options.enableEqualities = qpOASES::BT_TRUE;
  qpProblem.setOptions(options);
  int nWsr = qpMaxIterations_;

  const auto status = qpProblem.init(H.data(), g.data(), A.data(), nullptr, nullptr, lbA.data(), ubA.data(), nWsr);
  if (status != qpOASES::SUCCESSFUL_RETURN) {
    std::cerr << "WBC infeasibility diagnostics: mode=" << mode
              << ", torque feedback offset=" << torqueOffset_.transpose()
              << ", measured joint velocity=" << rbdStateMeasured.tail(info_.actuatedDofNum).transpose() << '\n';
    throw std::runtime_error("WBC QP failed, qpOASES status " + std::to_string(static_cast<int>(status)));
  }
  vector_t qpSol(getNumDecisionVars());

  if (qpProblem.getPrimalSolution(qpSol.data()) != qpOASES::SUCCESSFUL_RETURN || !qpSol.allFinite()) {
    throw std::runtime_error("WBC QP returned no finite solution");
  }
  return qpSol;
}

Task WeightedWbc::formulateConstraints() {
  if (disableTorqueLimits_) {
    return formulateFloatingBaseEomTask() + formulateFrictionConeTask() + formulateNoContactMotionTask();
  }
  return formulateFloatingBaseEomTask() + formulateTorqueLimitsTask() + formulateFrictionConeTask() + formulateNoContactMotionTask();
}

Task WeightedWbc::formulateWeightedTasks(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period) {
  return formulateSwingLegTask() * weightSwingLeg_ + formulateBaseAccelTask(stateDesired, inputDesired, period) * weightBaseAccel_ +
         formulateContactForceTask(inputDesired) * weightContactForce_;
}

void WeightedWbc::loadTasksSetting(const std::string& taskFile, bool verbose) {
  WbcBase::loadTasksSetting(taskFile, verbose);

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  disableTorqueLimits_ = pt.get<bool>("wbc.disableTorqueLimits", false);
  if (disableTorqueLimits_) {
    std::cerr << "WARNING: WBC joint torque constraints are disabled\n";
  }
  qpMaxIterations_ = pt.get<int>("wbc.maxIterations", 20);
  if (qpMaxIterations_ <= 0) {
    throw std::invalid_argument("wbc.maxIterations must be positive");
  }
  std::string prefix = "weight.";
  if (verbose) {
    std::cerr << "\n #### WBC weight:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, weightSwingLeg_, prefix + "swingLeg", verbose);
  loadData::loadPtreeValue(pt, weightBaseAccel_, prefix + "baseAccel", verbose);
  loadData::loadPtreeValue(pt, weightContactForce_, prefix + "contactForce", verbose);
}

}  // namespace legged
