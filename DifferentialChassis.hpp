#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Differential-drive chassis executor driving two SimpleMotor instances
constructor_args:
  - left_motor: '@&left_motor'
  - right_motor: '@&right_motor'
  - nominal_dt_seconds: 0.010
  - max_dt_seconds: 0.100
template_args: []
required_hardware: []
depends:
  - SimpleMotor
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "SimpleMotor.hpp"
#include "app_framework.hpp"
#include "libxr.hpp"

class DifferentialChassis : public LibXR::Application {
 public:
  struct Feedback {
    SimpleMotor::Feedback left;
    SimpleMotor::Feedback right;
  };

  enum class CommandMode : uint8_t {
    STOP,
    WHEEL_SPEED,
    WHEEL_DUTY,
  };

  struct Command {
    CommandMode mode = CommandMode::STOP;
    float left_speed = 0.0F;
    float right_speed = 0.0F;
    uint32_t sequence = 0U;
  };

  DifferentialChassis(SimpleMotor* left_motor, SimpleMotor* right_motor,
                      float nominal_dt_seconds, float max_dt_seconds)
      : left_motor_(left_motor),
        right_motor_(right_motor),
        nominal_dt_seconds_(nominal_dt_seconds),
        max_dt_seconds_(max_dt_seconds) {
    ASSERT(left_motor_ != nullptr);
    ASSERT(right_motor_ != nullptr);
    ASSERT(std::isfinite(nominal_dt_seconds_) && nominal_dt_seconds_ > 0.0F);
    ASSERT(std::isfinite(max_dt_seconds_) && max_dt_seconds_ >= nominal_dt_seconds_);
    instance_ = this;
  }

  DifferentialChassis(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
                      SimpleMotor* left_motor, SimpleMotor* right_motor,
                      float nominal_dt_seconds, float max_dt_seconds)
      : DifferentialChassis(left_motor, right_motor, nominal_dt_seconds,
                            max_dt_seconds) {
    UNUSED(hw);
    app.Register(*this);
  }

  static DifferentialChassis* Instance() { return instance_; }

  void OnMonitor() override {}

  LibXR::ErrorCode Update() { return UpdateWithDt(MeasureDtSeconds()); }

  LibXR::ErrorCode Update(float dt_seconds) {
    return UpdateWithDt(ResolveDtSeconds(dt_seconds));
  }

  void Stop() {
    command_mode_ = CommandMode::STOP;
    RelaxWheels();
  }

  CommandMode GetCommandMode() const { return command_mode_; }

  const Feedback& GetFeedback() const { return feedback_; }

  LibXR::ErrorCode DriveSpeed(float left, float right, float dt_seconds) {
    command_mode_ = CommandMode::WHEEL_SPEED;
    left_motor_->SetTargetSpeed(left);
    right_motor_->SetTargetSpeed(right);
    return Update(dt_seconds);
  }

  LibXR::ErrorCode DriveDuty(float left, float right, float dt_seconds) {
    command_mode_ = CommandMode::WHEEL_DUTY;
    left_motor_->SetOpenLoopDuty(left);
    right_motor_->SetOpenLoopDuty(right);
    return Update(dt_seconds);
  }

 private:
  LibXR::ErrorCode UpdateWithDt(float dt_seconds) {
    if (command_mode_ == CommandMode::STOP) {
      CaptureFeedback();
      return LibXR::ErrorCode::OK;
    }

    const LibXR::ErrorCode result = UpdateWheels(dt_seconds);
    if (result != LibXR::ErrorCode::OK) {
      Stop();
    }
    return result;
  }

  LibXR::ErrorCode UpdateWheels(float dt_seconds) {
    const LibXR::ErrorCode left_result = left_motor_->Update(dt_seconds);
    const LibXR::ErrorCode right_result = right_motor_->Update(dt_seconds);
    CaptureFeedback();

    if (left_result != LibXR::ErrorCode::OK) {
      DisableWheels();
      return left_result;
    }
    if (right_result != LibXR::ErrorCode::OK) {
      DisableWheels();
      return right_result;
    }
    if (!HasActiveCommand()) {
      DisableWheels();
      return LibXR::ErrorCode::OK;
    }
    return EnableWheels();
  }

  LibXR::ErrorCode EnableWheels() {
    const LibXR::ErrorCode left_result = left_motor_->Enable();
    if (left_result != LibXR::ErrorCode::OK) {
      DisableWheels();
      return left_result;
    }

    const LibXR::ErrorCode right_result = right_motor_->Enable();
    if (right_result != LibXR::ErrorCode::OK) {
      DisableWheels();
      return right_result;
    }

    return LibXR::ErrorCode::OK;
  }

  void DisableWheels() {
    left_motor_->Disable();
    right_motor_->Disable();
  }

  void RelaxWheels() {
    left_motor_->Relax();
    right_motor_->Relax();
    CaptureFeedback();
  }

  bool HasActiveCommand() const {
    return left_motor_->HasActiveCommand() || right_motor_->HasActiveCommand();
  }

  void CaptureFeedback() {
    feedback_.left = left_motor_->GetFeedback();
    feedback_.right = right_motor_->GetFeedback();
  }

  float MeasureDtSeconds() {
    const LibXR::MicrosecondTimestamp now = LibXR::Timebase::GetMicroseconds();
    float dt_seconds = nominal_dt_seconds_;
    if (has_update_timestamp_) {
      dt_seconds = (now - last_update_timestamp_).ToSecondf();
    }
    last_update_timestamp_ = now;
    has_update_timestamp_ = true;
    return SanitizeDtSeconds(dt_seconds);
  }

  float SanitizeDtSeconds(float dt_seconds) const {
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F) {
      return nominal_dt_seconds_;
    }
    return std::min(dt_seconds, max_dt_seconds_);
  }

  float ResolveDtSeconds(float dt_seconds) {
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F) {
      return MeasureDtSeconds();
    }

    last_update_timestamp_ = LibXR::Timebase::GetMicroseconds();
    has_update_timestamp_ = true;
    return SanitizeDtSeconds(dt_seconds);
  }

  inline static DifferentialChassis* instance_ = nullptr;
  SimpleMotor* left_motor_ = nullptr;
  SimpleMotor* right_motor_ = nullptr;
  Feedback feedback_{};
  LibXR::MicrosecondTimestamp last_update_timestamp_{};
  float nominal_dt_seconds_;
  float max_dt_seconds_;
  CommandMode command_mode_ = CommandMode::STOP;
  bool has_update_timestamp_ = false;
};
