#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 通过闭环实验估计实装机构等效惯量、粘性阻尼和库仑摩擦，为云台 LQR、前馈和仿真提供参数依据 / Closed-loop identification of inertia, viscous damping and Coulomb friction for gimbal modeling
standalone: true
depends:
- id: QDU-Robomaster/Motor
  ref: same-or-dev
- id: QDU-Robomaster/RMMotor
  ref: same-or-dev
- id: QDU-Robomaster/DMMotor
  ref: same-or-dev
- id: xrobot-org/BMI088
  ref: same-or-dev
- id: xrobot-org/MadgwickAHRS
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include "MotorIdentifier.hpp"
#include "libxr_cb.hpp"
#include "thread.hpp"

// Instantiate motor, BMI088 and AHRS BEFORE this module in YAML.
// Owns Update/Control/Relax during identification on one 2 ms thread.
// With an optional control callback, borrows the motor from its controller
// only while Busy(). Otherwise retains the standalone idle behavior.
// Instantiation starts the thread; command_ stays zero.
class SysID : public SysId::MotorIdentifier {
public:
  // Route the unmodified motor driver through this bus in YAML.
  static LibXR::CAN &Observe(LibXR::CAN &physical) {
    return SysId::CanCommandObserver::Bus(physical);
  }
  struct Param {
    uint32_t feedback_id = 0;
    float feedback_torque_sign = 1.0f;
    const char *gyro_topic_name = "bmi088_gyro";
    const char *euler_topic_name = "ahrs_euler";
    uint32_t gyro_axis = 2;
    float gyro_sign = 1.0f;
    float pitch_zero = 0.0f;
    float min_position = -1000000.0f;
    float max_position = 1000000.0f;
    float max_travel = 0.0f;
    float amplitude = .07f;
    float kp = 2.0f;
    float kd = .12f;
    float torque_limit = .20f;
    uint32_t tx_id = 0;
    uint32_t tx_byte_offset = 0;
    SysId::CanCommandObserver::Encoding tx_encoding =
        SysId::CanCommandObserver::Encoding::SIGNED16;
    float tx_torque_scale = 1.0f;
    float tx_torque_bias = 0.0f;
    float torque_constant = 0.0f;
    uint32_t seed = 0xACE1;
    uint32_t task_stack_depth = 2048;
    SysId::FrictionSweep::Param sweep = {};
  };

  // motor/can_bus refer to an existing motor and its actual CAN bus.
  // Topics: Eigen::Matrix<float,3,1> in rad/s and EulerAngle<float> in rad.
  // Axis/sign apply AFTER mounting rotation. Fix base/big yaw and pitch near
  // calibrated zero: an arbitrary body-axis gyro component is not yaw rate.
  // control(true) must wait until the normal controller stops accessing the
  // motor; control(false) returns it after the final Relax. No Gimbal dependency.
  SysID(Motor &motor, LibXR::CAN &can_bus, const Param &param,
        const LibXR::Callback<bool> &control = {})
      : SysID(motor, can_bus, param, control, {}) {}

  SysID(Motor &motor, LibXR::CAN &can_bus, const Param &param,
        const LibXR::Callback<bool> &control, const SysId::Experiment::PitchParam &pitch)
      : controlled_motor_(motor), control_(control) {
    const bool MOTOR_BOUND =
        Bind(motor, can_bus, param.feedback_id, param.feedback_torque_sign);
    const bool IMU_BOUND =
        BindImu(param.gyro_topic_name, param.euler_topic_name, param.gyro_axis,
                param.gyro_sign, param.pitch_zero);
    const bool COMMAND_BOUND =
        ConfigureCommand({.tx_id = param.tx_id,
                          .byte_offset = param.tx_byte_offset,
                          .encoding = param.tx_encoding,
                          .torque_scale = param.tx_torque_scale,
                          .torque_bias = param.tx_torque_bias},
                         param.torque_constant);
    if (!MOTOR_BOUND || !IMU_BOUND || !COMMAND_BOUND ||
        param.task_stack_depth < 1024) {
      Cancel(Status::BAD_INPUT);
      if (control_.Empty()) controlled_motor_.Relax();
      return;
    }
    min_position_ = param.min_position;
    max_position_ = param.max_position;
    max_travel_ = param.max_travel;
    amplitude_ = param.amplitude;
    kp_ = param.kp;
    kd_ = param.kd;
    torque_limit_ = param.torque_limit;
    seed_ = param.seed;
    sweep_param_ = param.sweep;
    if (pitch.enabled) ConfigurePitch(pitch);
    command_ = 0;
    if (control_.Empty()) controlled_motor_.Relax();
    ready_ = true;
    thread_.Create(this, ThreadFunc, "sysid", param.task_stack_depth,
                   LibXR::Thread::Priority::HIGH);
  }

  volatile bool ready_ = false;

  // Ozone: expand watch_ only. Write command_ on the instance, not this snapshot.
  struct Watch {
    bool ready, pitch, busy, done;
    uint32_t command, stage, count;
    Status status;
    float time_s, motor_position, pitch_rad, omega_imu, omega_motor;
    float target_pitch, target_rate, torque_cmd, torque_feedback;
    uintptr_t data_addr;
    uint32_t data_size;
  };
  Watch watch_{};

  void Update() {
    PollOnce();
    const bool pitch = PitchEnabled();
    watch_ = {ready_, pitch, Busy(), done_, command_, stage_, count_, status_,
              time_s_, measured_position_, pitch_imu_, omega_imu_, omega_motor_,
              pitch ? pitch_run_.target : 0.f, omega_ref_, tau_cmd_, measured_torque_,
              pitch ? data_addr_ : reinterpret_cast<uintptr_t>(&capture_),
              pitch ? data_size_ : static_cast<uint32_t>(sizeof(capture_))};
  }

private:
  // One thread iteration. Attached mode never reads/writes the motor while idle.
  void PollOnce() {
    if (!ready_) return;
    if (control_.Empty()) {
      if (!Poll()) {
        controlled_motor_.Update();
        controlled_motor_.Relax();
      }
      return;
    }
    if (!Busy() && !owns_motor_) {
      UpdateImu(LibXR::Timebase::GetMicroseconds());
      return;
    }
    if (!owns_motor_) {
      control_.Run(false, true);
      owns_motor_ = true;
    }
    Poll();
    if (!Busy()) {
      control_.Run(false, false);
      owns_motor_ = false;
    }
  }

private:
  static void ThreadFunc(SysID *self) {
    for (;;) {
      self->Update();
      LibXR::Thread::Sleep(2);
    }
  }
  Motor &controlled_motor_;
  LibXR::Callback<bool> control_;
  bool owns_motor_ = false;
  LibXR::Thread thread_;
};
