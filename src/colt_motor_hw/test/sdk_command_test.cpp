#include <colt_motor_hw/HybridCommand.h>
#include <colt_motor_hw/SdkTorqueCommand.h>
#include <unitreeMotor/unitreeMotor.h>
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>

// Encodes in memory only; never opens a serial port or sends a motor command.
TEST(UnitreeSdkCommand, EncodesLimitedTorqueOnlyCommandWithoutMotorSidePd) {
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  ASSERT_GT(ratio, 1.0);
  for (int sign: {-1,1}) {
    colt_motor_hw::JointMapping mapping(0,0,sign,ratio);
    colt_motor_hw::JointLimits limits{-2,2,0.001,0.01,20};
    const auto evaluated=colt_motor_hw::evaluateHybridCommand(mapping,{0,0},{1,0,40,0,0},limits);
    EXPECT_DOUBLE_EQ(evaluated.limitedOutputTorque,20);
    MotorCmd cmd=colt_motor_hw::encodeTorqueOnlyForValidation(2,evaluated.rotorFeedforward,ratio,20);
    ASSERT_EQ(cmd.hex_len, sizeof(ControlData_t));
    ControlData_t raw{};
    std::memcpy(&raw, cmd.get_motor_send_data(), sizeof(raw));
    EXPECT_EQ(raw.mode.id,2);
    EXPECT_EQ(raw.mode.status,cmd.mode);
    EXPECT_EQ(raw.comd.k_pos,0);
    EXPECT_EQ(raw.comd.k_spd,0);
    EXPECT_EQ(raw.comd.pos_des,0);
    EXPECT_EQ(raw.comd.spd_des,0);
    EXPECT_NEAR(raw.comd.tor_des/256.0, evaluated.rotorFeedforward, 1.0/256.0);
    EXPECT_LE(std::abs(raw.comd.tor_des/256.0)*ratio, 20.0);
  }
}

TEST(UnitreeSdkCommand, RejectsExcessOrInvalidInputBeforeEncoding) {
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  EXPECT_THROW(colt_motor_hw::encodeTorqueOnlyForValidation(2,21.0/ratio,ratio,20),std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::encodeTorqueOnlyForValidation(15,0,ratio,20),std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::encodeTorqueOnlyForValidation(2,0,ratio,21),std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::encodeTorqueOnlyForValidation(2,NAN,ratio,20),std::invalid_argument);
}
