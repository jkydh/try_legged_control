#include <unitreeMotor/unitreeMotor.h>
#include <colt_motor_hw/FeedbackFrame.h>
#include <crc/crc_ccitt.h>
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>

TEST(UnitreeSdkFeedback, DecodesSignedVelocityPositionAndTorque) {
  for (int rawSpeed : {-5, 0, 5}) {
    MotorData_t frame{};
    frame.head[0] = 0xfd; frame.head[1] = 0xee;
    frame.mode.id = 2; frame.mode.status = 1;
    frame.fbk.speed = rawSpeed; frame.fbk.pos = 32768; frame.fbk.torque = 256;
    frame.CRC16 = crc_ccitt(0, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame)-2);
    MotorData data{};
    data.motorType = MotorType::GO_M8010_6; data.hex_len = sizeof(frame);
    std::memcpy(data.get_motor_recv_data(), &frame, sizeof(frame));
    ASSERT_TRUE(data.extract_data(&data));
    EXPECT_TRUE(data.correct);
    EXPECT_EQ(data.motor_id, 2);
    EXPECT_EQ(data.mode, 1);
    // Half of one raw position tick (2*pi/32768) covers SDK constant rounding.
    EXPECT_NEAR(data.q, 2 * 3.141592653589793, 1e-4);
    EXPECT_NEAR(data.dq, rawSpeed * 2 * 3.141592653589793 / 256, 1e-5);
    EXPECT_NEAR(data.tau, 1.0, 1e-6);
  }
}

TEST(UnitreeSdkFeedback, RejectsCorruptedChecksum) {
  MotorData_t frame{};
  frame.head[0] = 0xfd; frame.head[1] = 0xee;
  frame.mode.id = 2; frame.mode.status = 1;
  frame.CRC16 = crc_ccitt(0, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame)-2);
  frame.fbk.speed = 5;  // Change payload after computing CRC.
  MotorData data{};
  data.motorType = MotorType::GO_M8010_6; data.hex_len = sizeof(frame);
  std::memcpy(data.get_motor_recv_data(), &frame, sizeof(frame));
  EXPECT_FALSE(data.extract_data(&data));
}

TEST(UnitreeSdkFeedback, DecodesMotorErrorField) {
  for (int error = 0; error <= 7; ++error) {
    MotorData_t frame{};
    frame.head[0] = 0xfd; frame.head[1] = 0xee;
    frame.mode.id = 2; frame.mode.status = 0;
    frame.fbk.MError = error;
    frame.fbk.temp = 42;
    frame.CRC16 = crc_ccitt(0, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame)-2);
    MotorData data{};
    data.motorType = MotorType::GO_M8010_6; data.hex_len = sizeof(frame);
    data.merror = -1;
    std::memcpy(data.get_motor_recv_data(), &frame, sizeof(frame));
    ASSERT_TRUE(data.extract_data(&data));
    EXPECT_EQ(data.merror, error);
    EXPECT_EQ(data.temp, 42);
  }
}

TEST(UnitreeSdkFeedback, RejectsCommandAndTruncatedHeadersAsFeedback) {
  const std::uint8_t feedback[] = {0xfd, 0xee};
  const std::uint8_t command[] = {0xfe, 0xee};
  EXPECT_TRUE(colt_motor_hw::isFeedbackHeader(feedback, sizeof(feedback)));
  EXPECT_FALSE(colt_motor_hw::isFeedbackHeader(command, sizeof(command)));
  EXPECT_FALSE(colt_motor_hw::isFeedbackHeader(feedback, 1));
  EXPECT_FALSE(colt_motor_hw::isFeedbackHeader(nullptr, 0));
}
