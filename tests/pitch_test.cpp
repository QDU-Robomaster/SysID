#include "SysID.hpp"
#include <cassert>
#include <cstring>
#include <cmath>
#include <iostream>

struct Owner {
  bool identifying = false;
  unsigned claims = 0, releases = 0;
};

struct FakeMotor : Motor {
  Owner &owner;
  LibXR::CAN &bus;
  Feedback feedback{};
  unsigned updates = 0, controls = 0, relaxes = 0;
  FakeMotor(Owner &o, LibXR::CAN &b) : owner(o), bus(b) {
    feedback.state = 1;
    feedback.position = -1.5f;
  }
  LibXR::ErrorCode Update() override {
    assert(owner.identifying);
    ++updates;
    return LibXR::ErrorCode::OK;
  }
  const Feedback &GetFeedback() override {
    assert(owner.identifying);
    return feedback;
  }
  void Control(const MotorCmd &cmd) override {
    assert(owner.identifying);
    assert(std::fabs(cmd.torque) <= .2f);
    ++controls;
    const auto raw = static_cast<uint16_t>((cmd.torque + 10) * 4095 / 20);
    LibXR::CAN::ClassicPack pack;
    pack.id = 6;
    pack.data[6] = (raw >> 8) & 0xf;
    pack.data[7] = raw & 0xff;
    bus.AddMessage(pack);
  }
  void Relax() override {
    assert(owner.identifying);
    ++relaxes;
    Control({MODE_TORQUE, 0});
  }
  void Enable() override {
    assert(owner.identifying);
    feedback.state = 1;
  }
};

using Gyro = LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>;
using Euler = LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>;
using Status = SysId::Experiment::Status;

int main() {
  Owner owner;
  LibXR::CAN physical;
  auto &observed = SysID::Observe(physical);
  FakeMotor motor(owner, observed);
  SysID::Param param;
  param.feedback_id = 0x205;
  param.tx_id = 6;
  param.tx_byte_offset = 6;
  param.tx_encoding = SysId::CanCommandObserver::Encoding::UNSIGNED12;
  param.tx_torque_scale = 20.0f / 4095;
  param.tx_torque_bias = -10;
  auto control = LibXR::Callback<bool>::Create(
      [](bool, Owner *o, bool identifying) {
        assert(o->identifying != identifying);
        o->identifying = identifying;
        if (identifying) ++o->claims;
        else ++o->releases;
      }, &owner);
  SysId::Experiment::PitchParam pitch;
  pitch.enabled = true;
  param.pitch_zero = .1f;
  param.feedback_torque_sign = -1;
  motor.feedback.torque = -.137f;
  SysID entry(motor, physical, param, control, pitch);
  assert(entry.ready_ && entry.data_addr_ && !entry.data_size_);
  float angle = 0, rate = 0;
  auto tick = [&](bool publish = true, bool receive = true) {
    LibXR::Timebase::now += 2000;
    if (publish) {
      Eigen::Matrix<float, 3, 1> g{};
      g(1) = rate;
      g(2) = 5;
      Gyro::Publish(g);
      Euler::Publish({angle + .1f});
    }
    if (receive) physical.Receive();
    entry.Update();
  };
  tick();
  assert(!motor.updates && !motor.controls);
  entry.command_ = 1;
  tick();
  assert(entry.status_ == Status::INVALID_COMMAND && !owner.identifying);
  for (unsigned cmd : {3U, 4U, 5U}) {
    entry.command_ = cmd;
    unsigned stages = 0;
    for (int i = 0; i < 12000 && entry.command_; ++i) {
      tick();
      if (!entry.stage_) assert(!entry.count_ && entry.data_size_ == 16);
      else stages |= 1U << entry.stage_;
      angle = entry.pitch_run_.target;
      rate = entry.pitch_run_.rate;
    }
    assert(entry.status_ == Status::DONE && !owner.identifying);
    assert(stages == (cmd == 5 ? 30U : 2U));
    const auto *bytes = reinterpret_cast<const unsigned char *>(entry.data_addr_);
    unsigned header[4];
    std::memcpy(header, bytes, 16);
    assert(!std::memcmp(bytes, "PIT1", 4) && header[1] == cmd);
    assert(header[2] == entry.count_ && header[3] == 24 && entry.count_ > 500);
    assert(entry.data_size_ == 16 + entry.count_ * 24);
    float previous = 0;
    bool positive = false, negative = false;
    for (unsigned i = 0; i < entry.count_; ++i) {
      float row[6];
      std::memcpy(row, bytes + 16 + i * 24, 24);
      assert(row[0] > previous && row[0] - previous < .012f);
      previous = row[0];
      assert(std::fabs(row[1] - row[4]) < .002f && row[3] == .137f);
      assert(row[4] >= -.30001f && row[4] <= .06001f);
      assert(std::fabs(row[2]) < .6f);
      if (cmd == 3) assert(std::fabs(row[5]) == .08f);
      if (cmd == 4) {
        const float w = 6.283185307f * 1.5f;
        assert(std::fabs(row[4] + .12f - .06f * std::sin(w * row[0])) < 1e-5f);
        assert(std::fabs(row[5] - .06f * w * std::cos(w * row[0])) < 1e-5f);
      }
      positive |= row[2] > .05f && row[5] > .05f;
      negative |= row[2] < -.05f && row[5] < -.05f;
    }
    assert(entry.watch_.pitch && entry.watch_.done && !entry.watch_.busy);
    assert(entry.watch_.data_addr == entry.data_addr_);
    assert(entry.watch_.data_size == 16 + 24 * entry.watch_.count);
    assert(positive && negative);
  }
  entry.command_ = 3;
  tick();
  entry.command_ = 0;
  tick();
  assert(entry.status_ == Status::MANUAL_STOP && !entry.count_);
  entry.command_ = 4;
  tick();
  for (int i = 0; i < 12; ++i) tick(false);
  assert(entry.status_ == Status::IMU_OFFLINE);
  entry.command_ = 5;
  tick();
  for (int i = 0; i < 26; ++i) tick(true, false);
  assert(entry.status_ == Status::MOTOR_OFFLINE);
  motor.feedback.temp = 75;
  entry.command_ = 3;
  tick();
  assert(entry.status_ == Status::OVER_TEMPERATURE);
  motor.feedback.temp = 20;
  entry.max_travel_ = .1f;
  entry.command_ = 3;
  tick();
  motor.feedback.position += .11f;
  tick();
  assert(entry.status_ == Status::TRAVEL_LIMIT);
  entry.max_travel_ = 0;
  entry.min_position_ = motor.feedback.position;
  entry.command_ = 3;
  tick();
  assert(entry.status_ == Status::POSITION_LIMIT);
  entry.min_position_ = -2;
  physical.queue_result = LibXR::ErrorCode::FAILED;
  entry.command_ = 4;
  tick();
  assert(entry.status_ == Status::TX_QUEUE_FAILED);
  assert(owner.claims == owner.releases && owner.claims == motor.relaxes);
  std::cout << "PASS: pitch trajectories, PIT1, signs, protection and ownership.\n";
}
