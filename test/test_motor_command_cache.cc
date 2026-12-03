// Offline command-cache regression: synthetic samples only; no ROS node or CAN.
#include "utils/motor_command_cache.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <string>

using namespace std::chrono_literals;

namespace {

/**
 * @brief 验证静止命令交接、超时处理、MIT 断帧外推与反馈有效性的离线夹具。
 */
class CommandHandoffTest : public ::testing::Test {
 protected:
  tele_arm_msgs::msg::MotorCommand Command(std::size_t _axis, int _mode = 4) {
    tele_arm_msgs::msg::MotorCommand value;
    value.motor_id = ids_[_axis];
    value.control_mode = _mode;
    value.position = 0.2;
    value.velocity = _mode == 3 ? 1.0 : 0.0;
    value.kp = 20.0;
    value.kd = 0.3;
    value.torque = -0.15;
    return value;
  }

  tele_arm_msgs::msg::ActuatorState State(std::size_t _axis, int _mode = 4) {
    tele_arm_msgs::msg::ActuatorState value;
    value.motor_id = ids_[_axis];
    value.is_connected = value.is_enabled = true;
    value.work_mode = _mode;
    value.position = 0.19;
    value.torque = -0.15;
    return value;
  }

  void Observe(const tele_arm_msgs::msg::ActuatorState& _value) {
    cache_.Observe(_value, now_, -1.0, 1.0, 3.0);
  }

  void SetUp() override {
    for (std::size_t i = 0; i < ids_.size(); ++i) {
      cache_.Store(Command(i), now_);
      Observe(State(i));
    }
  }

  bool Hold() {
    std::string reason;
    return cache_.HoldMit(ids_, now_, 100ms, 50ms, reason);
  }

 protected:
  tele_arm_driver::MotorCommandCache cache_;
  tele_arm_driver::MotorCommandCache::Clock::time_point now_{1s};
  std::array<std::string, 4> ids_{"head_arm_j1", "head_arm_j2", "head_arm_j3",
                                  "head_arm_j4"};
};

}  // namespace

TEST_F(CommandHandoffTest, MitHandoffKeepsOriginalReferenceAfterTimeout) {
  ASSERT_TRUE(Hold());
  now_ += 1s;
  for (std::size_t i = 0; i < ids_.size(); ++i) {
    Observe(State(i));
    ASSERT_TRUE(cache_.Read(ids_[i], now_, 100ms));
    EXPECT_EQ(*cache_.Read(ids_[i], now_, 100ms), Command(i));
  }
}

TEST_F(CommandHandoffTest,
       FeedbackPublicationPreservesSamplesAndCannotRenewHold) {
  EXPECT_FALSE(cache_.ReadFeedback("tail_arm_j1"));
  auto sample = State(0);
  sample.header.stamp.sec = 1;
  Observe(sample);
  ASSERT_TRUE(Hold());
  now_ += 60ms;
  for (int repeat = 0; repeat < 3; ++repeat) {
    const auto published = cache_.ReadFeedback(ids_[0]);
    ASSERT_TRUE(published);
    EXPECT_EQ(*published, sample);
  }
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
  // 单路新 CAN 采样只更新该路；命令失能不清除最后的真实反馈。
  sample.header.stamp.nanosec = 60000000;
  sample.is_enabled = false;
  Observe(sample);
  EXPECT_EQ(*cache_.ReadFeedback(ids_[0]), sample);
  EXPECT_EQ(*cache_.ReadFeedback(ids_[1]), State(1));
  cache_.erase(ids_[0]);
  EXPECT_EQ(*cache_.ReadFeedback(ids_[0]), sample);
}

TEST_F(CommandHandoffTest, MitWithoutHandoffStillDisables) {
  now_ += 100ms;
  for (const auto& id : ids_)
    EXPECT_EQ(cache_.Read(id, now_, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest, MovingOrExpiredMitCannotHandoff) {
  auto moving = Command(3);
  moving.velocity = 0.1;
  cache_.Store(moving, now_);
  EXPECT_FALSE(Hold());
  cache_.Store(Command(3), now_);
  now_ += 100ms;
  EXPECT_FALSE(Hold());
}

TEST_F(CommandHandoffTest,
       IdenticalTailPreservesMitHandoffChangedTailRevokesIt) {
  ASSERT_TRUE(Hold());
  now_ += 2ms;
  cache_.Store(Command(0), now_);
  auto changed = Command(1);
  changed.position += 0.01;
  cache_.Store(changed, now_);
  now_ += 200ms;
  Observe(State(0));
  Observe(State(1));
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 4);
  EXPECT_EQ(cache_.Read(ids_[1], now_, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest, FeedbackFaultRevokesMitHandoff) {
  ASSERT_TRUE(Hold());
  auto fault = State(0);
  fault.error_code = 1;
  Observe(fault);
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
  Observe(State(0));
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest, PositionTimeoutRetainsTargetAndSetsZeroSpeed) {
  auto position = Command(0, 3);
  cache_.Store(position, now_);
  Observe(State(0, 3));
  now_ += 100ms;
  Observe(State(0, 3));
  auto held = cache_.Read(ids_[0], now_, 100ms);
  ASSERT_TRUE(held);
  EXPECT_EQ(held->control_mode, 3);
  EXPECT_DOUBLE_EQ(held->position, position.position);
  EXPECT_DOUBLE_EQ(held->velocity, 0.0);
  now_ += 1s;
  Observe(State(0, 3));
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 3);
  auto next = position;
  next.position = 0.4;
  cache_.Store(next, now_);
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->position, 0.4);
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->velocity, 1.0);
}

TEST_F(CommandHandoffTest, PositionHoldRequiresHealthyFeedback) {
  cache_.Store(Command(0, 3), now_);
  Observe(State(0, 3));
  now_ += 100ms;
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
  Observe(State(0, 3));
  ASSERT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 3);
  auto fault = State(0, 3);
  fault.is_enabled = false;
  Observe(fault);
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest, VelocityStopsAndGripperKeepsPriorBehavior) {
  cache_.Store(Command(0, 2), now_);
  tele_arm_msgs::msg::MotorCommand gripper;
  gripper.motor_id = "head_arm_gripper";
  gripper.control_mode = 5;
  gripper.position = 0.3;
  cache_.Store(gripper, now_);
  now_ += 1s;
  const auto stopped = cache_.Read(ids_[0], now_, 100ms);
  EXPECT_EQ(stopped->control_mode, 2);
  EXPECT_DOUBLE_EQ(stopped->velocity, 0.0);
  EXPECT_EQ(cache_.Read(gripper.motor_id, now_, 100ms)->control_mode, 5);
}

TEST_F(CommandHandoffTest, ExplicitStopAndCacheEraseClearHold) {
  ASSERT_TRUE(Hold());
  auto stop = Command(0);
  stop.control_mode = 0;
  cache_.Store(stop, now_);
  EXPECT_EQ(cache_.Read(ids_[0], now_, 100ms)->control_mode, 0);
  cache_.erase(ids_[1]);
  EXPECT_FALSE(cache_.Read(ids_[1], now_, 100ms));
  cache_.clear();
  for (const auto& id : ids_) EXPECT_FALSE(cache_.Read(id, now_, 100ms));
}

TEST_F(CommandHandoffTest, MitGapPredictionIsBoundedAndDoesNotRenewWatchdog) {
  auto c = Command(0);
  c.velocity = 2.;
  ASSERT_TRUE(cache_.Store(c, now_));
  EXPECT_DOUBLE_EQ(cache_.Read(ids_[0], now_ + 1ms, 100ms)->position, .2);
  EXPECT_NEAR(cache_.Read(ids_[0], now_ + 12ms, 100ms)->position, .224, 1e-12);
  EXPECT_NEAR(cache_.Read(ids_[0], now_ + 80ms, 100ms)->position, .24, 1e-12);
  EXPECT_EQ(cache_.Read(ids_[0], now_ + 100ms, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest,
       MitGapPredictionUsesNewPacketAndKeepsOtherModesUnchanged) {
  auto c = Command(0);
  c.velocity = -2.;
  ASSERT_TRUE(cache_.Store(c, now_));
  EXPECT_NEAR(cache_.Read(ids_[0], now_ + 8ms, 100ms)->position, .184, 1e-12);
  c.position = .19;
  c.velocity = 0.;
  ASSERT_TRUE(cache_.Store(c, now_ + 8ms));
  EXPECT_DOUBLE_EQ(cache_.Read(ids_[0], now_ + 20ms, 100ms)->position, .19);
  for (int mode : {0, 2, 3, 5}) {
    c.control_mode = mode;
    c.velocity = 2.;
    ASSERT_TRUE(cache_.Store(c, now_));
    EXPECT_DOUBLE_EQ(cache_.Read(ids_[0], now_ + 20ms, 100ms)->position, .19);
  }
}

TEST_F(CommandHandoffTest, LateMitPacketKeepsItsSourcePhaseAndDeadline) {
  auto c = Command(0);
  c.velocity = 2.;
  ASSERT_TRUE(cache_.Store(c, now_, now_ - 10ms));
  EXPECT_NEAR(cache_.Read(ids_[0], now_ + 2ms, 100ms)->position, .224, 1e-12);
  EXPECT_EQ(cache_.Read(ids_[0], now_ + 90ms, 100ms)->control_mode, 0);
}

TEST_F(CommandHandoffTest, InvalidSourceCannotReplaceOrRenewTheAcceptedPacket) {
  auto c = Command(0);
  c.velocity = 2.;
  ASSERT_TRUE(cache_.Store(c, now_));
  c.position = -.5;
  EXPECT_FALSE(cache_.Store(c, now_ + 40ms, now_));
  EXPECT_FALSE(cache_.Store(c, now_ + 40ms, now_ + 41ms));
  EXPECT_NEAR(cache_.Read(ids_[0], now_ + 50ms, 100ms)->position, .24, 1e-12);
  EXPECT_EQ(cache_.Read(ids_[0], now_ + 100ms, 100ms)->control_mode, 0);
}
