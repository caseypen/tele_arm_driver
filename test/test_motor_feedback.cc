// Offline native-feedback regression: synthetic samples only; no ROS node or CAN.
#include "utils/motor_feedback.h"
#include "utils/motor_command_cache.h"
#include <gtest/gtest.h>
#include <limits>

using tele_arm_driver::MotorFeedback;
using namespace std::chrono_literals;
namespace {
/**
 * @brief 验证静止命令交接、超时处理与反馈有效性的离线夹具。
 */
class CommandHandoffTest : public ::testing::Test {
 protected:
  /**
   * @brief 构造用于交接测试的有界命令。
   * @param _axis 四关节索引。
   * @param _mode 命令控制模式。
   * @return 测试命令副本。
   */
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

  /**
   * @brief 构造已连接且已使能的电机反馈。
   * @param _axis 四关节索引。
   * @param _mode 反馈工作模式。
   * @return 测试反馈副本。
   */
  tele_arm_msgs::msg::ActuatorState State(std::size_t _axis, int _mode = 4) {
    tele_arm_msgs::msg::ActuatorState value;
    value.motor_id = ids_[_axis];
    value.is_connected = value.is_enabled = true;
    value.work_mode = _mode;
    value.position = 0.19;
    value.torque = -0.15;
    return value;
  }

  /**
   * @brief 按夹具当前时刻记录真实反馈与运动边界。
   * @param _value 待记录的反馈。
   */
  void Observe(const tele_arm_msgs::msg::ActuatorState& _value) {
    cache_.Observe(_value, now_, -1.0, 1.0, 3.0);
  }

  /**
   * @brief 填充初始命令或反馈，建立本夹具的测试前提。
   */
  void SetUp() override {
    for (std::size_t i = 0; i < ids_.size(); ++i) {
      cache_.Store(Command(i), now_);
      Observe(State(i));
    }
  }

  /**
   * @brief 尝试将四关节静止 MIT 命令交接给缓存。
   * @return 交接成功时返回 true。
   */
  bool Hold() {
    std::string reason;
    return cache_.HoldMit(ids_, now_, 100ms, 50ms, reason);
  }

 protected:
  /// @brief 被测命令与反馈缓存。
  tele_arm_driver::MotorCommandCache cache_;
  /// @brief 夹具控制的单调时钟接收时刻。
  tele_arm_driver::MotorCommandCache::Clock::time_point now_{1s};
  /// @brief 按 j1 至 j4 排列的测试电机 ID。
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

TEST_F(CommandHandoffTest, QueryReportsOnlyFreshSentMitAndNeverRenewsIt) {
  using Reply = tele_arm_msgs::srv::GetMitReference::Response;
  auto read = [&] { return cache_.GetMitReference(ids_[0], now_, 50ms); };
  EXPECT_EQ(read().state, Reply::UNAVAILABLE);  // accepted but not sent
  const auto cmd = Command(0);
  cache_.RecordMitWrite(cmd, .18, true, now_);
  EXPECT_EQ(read().state, Reply::STREAMING);
  EXPECT_DOUBLE_EQ(read().command.position, .18);
  ASSERT_TRUE(Hold());
  EXPECT_NE(read().state, Reply::DRIVER_HOLD);  // prior write differs from hold
  cache_.RecordMitWrite(cmd, cmd.position, true, now_);
  EXPECT_EQ(read().state, Reply::DRIVER_HOLD);
  EXPECT_EQ(read().command, cmd);
  now_ += 49ms;
  EXPECT_NEAR(read().age_s, .049, 1e-9);
  now_ += 1ms;
  EXPECT_EQ(read().state, Reply::UNAVAILABLE);
  Observe(State(0));
  cache_.RecordMitWrite(cmd, cmd.position, false, now_);
  EXPECT_EQ(read().state, Reply::UNAVAILABLE);
  cache_.erase(ids_[0]);
  EXPECT_EQ(read().state, Reply::NO_REFERENCE);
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

namespace {
/**
 * @brief 验证五路真实 CAN 样本聚合规则的离线夹具。
 */
class FeedbackTest : public ::testing::Test {
 protected:
  /**
   * @brief 构造指定通道和 ROS 时间戳的反馈。
   * @param _index 五路电机索引。
   * @param _millisecond ROS 时间戳的毫秒部分。
   * @return 测试反馈副本。
   */
  MotorFeedback::State State(std::size_t _index, int _millisecond = 1) {
    MotorFeedback::State result;
    result.motor_id = feedback_.motor_ids()[_index];
    result.header.stamp.sec = 100;
    result.header.stamp.nanosec = _millisecond * 1000000;
    result.position = 0.1 * _index;
    result.velocity = -0.2 * _index;
    result.torque = 0.3 * _index;
    result.is_enabled = result.is_connected = true;
    result.work_mode = _index == 4 ? 5 : 2;
    return result;
  }

  /**
   * @brief 为五路电机记录同一轮反馈。
   * @param _millisecond ROS 时间戳的毫秒部分。
   */
  void RecordAll(int _millisecond = 1) {
    for (std::size_t i = 0; i < 5; ++i)
      feedback_.Record(i, State(i, _millisecond), now_);
  }

  /**
   * @brief 记录并发布首轮有效反馈，使聚合器进入就绪状态。
   */
  void MakeReady() {
    RecordAll();
    ASSERT_TRUE(feedback_.Feedback(now_)->valid);
  }

 protected:
  /// @brief 被测五路反馈聚合器。
  MotorFeedback feedback_{"head_arm"};
  /// @brief 夹具控制的当前时刻。
  MotorFeedback::Clock::time_point now_{1s};
};

TEST_F(FeedbackTest, StartupWaitsForEveryPhysicalActuator) {
  EXPECT_FALSE(feedback_.Feedback(now_));
  for (std::size_t i = 0; i < 4; ++i) feedback_.Record(i, State(i), now_);
  EXPECT_FALSE(feedback_.Feedback(now_));
  feedback_.Record(4, State(4), now_);
  const auto output = feedback_.Feedback(now_);
  ASSERT_TRUE(output);
  EXPECT_TRUE(output->valid);
  EXPECT_EQ(output->sample_id, 1u);
}

TEST_F(FeedbackTest, SamplePreservesOutputShaftValuesAndNames) {
  RecordAll();
  const auto output = feedback_.Feedback(now_);
  ASSERT_TRUE(output);
  EXPECT_EQ(output->motor_names,
            (std::vector<std::string>{"motor1", "motor2", "extension_motor",
                                      "motor5", "gripper_motor"}));
  for (std::size_t i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(output->positions[i], State(i).position);
    EXPECT_DOUBLE_EQ(output->velocities[i], State(i).velocity);
    EXPECT_DOUBLE_EQ(output->efforts[i], State(i).torque);
  }
}

TEST_F(FeedbackTest, RepeatedPublishAndPartialCanUpdatesCannotRenewSample) {
  MakeReady();
  EXPECT_FALSE(feedback_.Feedback(now_ + 1ms));
  for (std::size_t i = 0; i < 4; ++i)
    feedback_.Record(i, State(i, 2), now_ + 1ms);
  EXPECT_FALSE(feedback_.Feedback(now_ + 1ms));
  feedback_.Record(4, State(4, 3), now_ + 2ms);
  const auto output = feedback_.Feedback(now_ + 2ms);
  ASSERT_TRUE(output);
  EXPECT_EQ(output->sample_id, 2u);
  EXPECT_EQ(output->header.stamp.nanosec, 2000000u);
}

TEST_F(FeedbackTest, AllUpdatedButFrozenRosClockDoesNotRenewSample) {
  MakeReady();
  RecordAll();
  EXPECT_FALSE(feedback_.Feedback(now_));
}

TEST_F(FeedbackTest, OutOfOrderRosClockDoesNotRenewSample) {
  RecordAll(4);
  ASSERT_TRUE(feedback_.Feedback(now_));
  RecordAll(2);
  EXPECT_FALSE(feedback_.Feedback(now_));
}

TEST_F(FeedbackTest, OneStaleActuatorFaultsEvenWithOtherChannelsUpdating) {
  MakeReady();
  now_ += 50ms;
  for (std::size_t i = 0; i < 4; ++i) feedback_.Record(i, State(i, 51), now_);
  const auto output = feedback_.Feedback(now_);
  ASSERT_TRUE(output);
  EXPECT_FALSE(output->valid);
  EXPECT_EQ(output->driver_state, 3);
  EXPECT_EQ(output->sample_id, 1u);
}

TEST_F(FeedbackTest, InitialDisabledMotorWaitsThenBecomesReady) {
  RecordAll();
  auto disabled = State(1);
  disabled.is_enabled = false;
  feedback_.Record(1, disabled, now_);
  EXPECT_FALSE(feedback_.Feedback(now_));
  feedback_.Record(1, State(1, 2), now_);
  ASSERT_TRUE(feedback_.Feedback(now_)->valid);
}

TEST_F(FeedbackTest, DisabledAfterReadinessFaultsImmediately) {
  MakeReady();
  auto disabled = State(2, 2);
  disabled.is_enabled = false;
  feedback_.Record(2, disabled, now_);
  ASSERT_TRUE(feedback_.Feedback(now_));
  EXPECT_FALSE(feedback_.Feedback(now_)->valid);
}

TEST_F(FeedbackTest, WrongModeAfterReadinessFaults) {
  MakeReady();
  auto wrong_mode = State(0, 2);
  wrong_mode.work_mode = 4;
  feedback_.Record(0, wrong_mode, now_);
  EXPECT_EQ(feedback_.Feedback(now_)->driver_state, 3);
}

TEST_F(FeedbackTest, InvalidIdentityOrFaultIsNotHiddenByStartupWaiting) {
  auto invalid = State(0);
  invalid.motor_id = "tail_arm_j0";
  feedback_.Record(0, invalid, now_);
  EXPECT_FALSE(feedback_.Feedback(now_)->valid);
  invalid = State(0);
  invalid.error_code = 8;
  feedback_.Record(0, invalid, now_);
  EXPECT_FALSE(feedback_.Feedback(now_)->valid);
}

TEST_F(FeedbackTest, NonfiniteFeedbackAndMalformedTimestampAreRejected) {
  RecordAll();
  auto invalid = State(0);
  invalid.torque = std::numeric_limits<double>::quiet_NaN();
  feedback_.Record(0, invalid, now_);
  EXPECT_FALSE(feedback_.Feedback(now_)->valid);
  invalid = State(0);
  invalid.header.stamp.nanosec = 1000000000u;
  feedback_.Record(0, invalid, now_);
  EXPECT_FALSE(feedback_.Feedback(now_)->valid);
}

TEST(FeedbackConfiguration, RejectsInvalidGroupAndTimeout) {
  EXPECT_THROW(MotorFeedback("invalid_arm"), std::invalid_argument);
  EXPECT_THROW(MotorFeedback("head_arm", 0.0), std::invalid_argument);
  EXPECT_THROW(
      MotorFeedback("head_arm", std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);
  MotorFeedback tail("tail_arm");
  EXPECT_EQ(tail.motor_ids()[2], "tail_arm_j3");
}
}  // namespace

#include "utils/motor_feedback.h"
#include <gtest/gtest.h>

using tele_arm_driver::MotorFeedback;
using namespace std::chrono_literals;

/**
 * @brief 复现发布取时与 CAN 反馈写入交错的离线夹具。
 */
class ReceiptRace : public ::testing::Test {
 protected:
  /**
   * @brief 构造用于接收时序测试的 MIT 或夹爪反馈。
   * @param _i 五路电机索引。
   * @param _ms ROS 时间戳的毫秒部分。
   * @return 测试反馈副本。
   */
  MotorFeedback::State Sample(std::size_t _i, int _ms) {
    MotorFeedback::State s;
    s.motor_id = feedback_.motor_ids()[_i];
    s.header.stamp.sec = 100;
    s.header.stamp.nanosec = _ms * 1000000;
    s.is_enabled = s.is_connected = true;
    s.work_mode = _i == 4 ? 5 : 4;
    return s;
  }

  /**
   * @brief 填充初始命令或反馈，建立本夹具的测试前提。
   */
  void SetUp() override {
    for (std::size_t i = 0; i < 5; ++i)
      feedback_.Record(i, Sample(i, 1), start_);
    ASSERT_TRUE(feedback_.Feedback(start_)->valid);
  }

 protected:
  /// @brief 被测五路反馈聚合器。
  MotorFeedback feedback_{"head_arm", 0.05, 4};
  /// @brief 接收与发布交错测试的时间原点。
  MotorFeedback::Clock::time_point start_{1s};
};

TEST_F(ReceiptRace, FreshPartialUpdateAfterPublishClockWaitsWithoutFault) {
  const auto publish_clock = start_ + 2ms;
  // Reproduce the interleaving: publish clock -> CAN Record -> feedback lock.
  feedback_.Record(2, Sample(2, 3), publish_clock + 1us);
  EXPECT_FALSE(feedback_.Feedback(publish_clock));
}

TEST_F(ReceiptRace, CompleteConcurrentUpdateRemainsValidAndAdvancesOnce) {
  const auto publish_clock = start_ + 2ms;
  for (std::size_t i = 0; i < 5; ++i)
    feedback_.Record(i, Sample(i, 3), publish_clock + (i + 1) * 1us);
  const auto output = feedback_.Feedback(publish_clock);
  ASSERT_TRUE(output);
  EXPECT_TRUE(output->valid);
  EXPECT_EQ(output->sample_id, 2u);
  EXPECT_EQ(output->header.stamp.nanosec, 3000000u);
  EXPECT_FALSE(feedback_.Feedback(publish_clock + 1ms));
}

TEST_F(ReceiptRace, OlderChannelStillExpiresAtSnapshotTimeout) {
  const auto publish_clock = start_ + 49ms;
  for (std::size_t i = 0; i < 4; ++i)
    feedback_.Record(i, Sample(i, 51), start_ + 50ms);
  const auto output = feedback_.Feedback(publish_clock);
  ASSERT_TRUE(output);
  EXPECT_FALSE(output->valid);
  EXPECT_EQ(output->driver_state, 3);
}

TEST_F(ReceiptRace, ConcurrentDisabledMotorStillFaults) {
  auto s = Sample(2, 3);
  s.is_enabled = false;
  feedback_.Record(2, s, start_ + 2ms + 1us);
  const auto output = feedback_.Feedback(start_ + 2ms);
  ASSERT_TRUE(output);
  EXPECT_FALSE(output->valid);
}

#include <gtest/gtest.h>
#include "utils/motor_feedback.h"
using tele_arm_driver::MotorFeedback;
TEST(NativeFeedback,
     MitAndVelocityRequireRealFreshEnabledSamplesInTheirExpectedMode) {
  for (int mode : {2, 4}) {
    MotorFeedback feedback("head_arm", .05, mode);
    const auto now = MotorFeedback::Clock::now();
    auto record = [&](int _round, int _actual_mode) {
      for (int i = 0; i < 5; ++i) {
        MotorFeedback::State state;
        state.motor_id = feedback.motor_ids()[i];
        state.header.stamp.sec = 1;
        state.header.stamp.nanosec = _round * 2000000;
        state.work_mode = i == 4 ? 5 : _actual_mode;
        state.is_connected = state.is_enabled = true;
        state.position = .1 * i;
        state.velocity = -.01221;
        state.torque = .81;
        feedback.Record(i, state, now);
      }
    };
    EXPECT_FALSE(feedback.Feedback(now));
    record(1, mode);
    auto first = feedback.Feedback(now);
    ASSERT_TRUE(first);
    EXPECT_TRUE(first->valid);
    EXPECT_DOUBLE_EQ(first->velocities[2], -.01221);
    EXPECT_FALSE(feedback.Feedback(now));
    auto stale = feedback.Feedback(now + std::chrono::milliseconds(51));
    ASSERT_TRUE(stale);
    EXPECT_FALSE(stale->valid);
    record(2, mode == 4 ? 2 : 4);
    auto wrong = feedback.Feedback(now);
    ASSERT_TRUE(wrong);
    EXPECT_FALSE(wrong->valid);
  }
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
