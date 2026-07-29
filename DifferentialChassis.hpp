#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Differential-drive chassis consuming primitive wheel motion commands and driving two injected SimpleMotor instances.
constructor_args:
  - left_motor: '@&left_motor'
  - right_motor: '@&right_motor'
  - command_topic_name: chassis_command
  - command_timeout_ms: 100
  - nominal_dt_seconds: 0.010
  - max_dt_seconds: 0.100
template_args: []
required_hardware: []
depends: [verdancy-org/SimpleMotor]
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "SimpleMotor.hpp"
#include "app_framework.hpp"
#include "libxr.hpp"
#include "ramfs.hpp"

class DifferentialChassis
{
 public:
  struct Feedback
  {
    SimpleMotor::Feedback left;
    SimpleMotor::Feedback right;
  };

  // Execution-level wheel primitives only; behavior state belongs upstream.
  enum class CommandMode : uint8_t
  {
    STOP,
    WHEEL_TARGET_DELTA,
    WHEEL_DUTY,
  };

  struct Command
  {
    CommandMode mode = CommandMode::STOP;
    float left_target = 0.0F;
    float right_target = 0.0F;
    uint32_t sequence = 0U;
  };

  DifferentialChassis(SimpleMotor* left_motor, SimpleMotor* right_motor,
                      const char* command_topic_name,
                      uint32_t command_timeout_ms, float nominal_dt_seconds,
                      float max_dt_seconds)
      : left_motor_(left_motor),
        right_motor_(right_motor),
        command_topic_(LibXR::Topic::CreateTopic<Command>(command_topic_name)),
        command_sub_(command_topic_),
        command_timeout_ms_(command_timeout_ms),
        nominal_dt_seconds_(nominal_dt_seconds),
        max_dt_seconds_(max_dt_seconds)
  {
    ASSERT(left_motor_ != nullptr);
    ASSERT(right_motor_ != nullptr);
    ASSERT(command_topic_name != nullptr && command_topic_name[0] != '\0');
    ASSERT(std::isfinite(nominal_dt_seconds_) && nominal_dt_seconds_ > 0.0F);
    ASSERT(std::isfinite(max_dt_seconds_) && max_dt_seconds_ >= nominal_dt_seconds_);
    command_sub_.StartWaiting();
  }

  DifferentialChassis(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
                      SimpleMotor* left_motor, SimpleMotor* right_motor,
                      const char* command_topic_name,
                      uint32_t command_timeout_ms, float nominal_dt_seconds,
                      float max_dt_seconds)
      : DifferentialChassis(left_motor, right_motor, command_topic_name,
                            command_timeout_ms, nominal_dt_seconds, max_dt_seconds)
  {
    UNUSED(hw);
    UNUSED(app);
  }

  void RegisterCommands(LibXR::RamFS& ramfs)
  {
    if (command_file_ != nullptr)
    {
      return;
    }

    command_file_ = new LibXR::RamFS::File(
        LibXR::RamFS::CreateCommand<DifferentialChassis*>("chassis", CommandThunk, this));
    ramfs.Add(*command_file_);
  }

  LibXR::ErrorCode Update() { return UpdateWithDt(MeasureDtSeconds()); }

  LibXR::ErrorCode Update(float dt_seconds)
  {
    return UpdateWithDt(ResolveDtSeconds(dt_seconds));
  }

  void Stop()
  {
    has_command_ = false;
    command_mode_ = CommandMode::STOP;
    RelaxWheels();
  }

  CommandMode GetCommandMode() const { return command_mode_; }

  const Feedback& GetFeedback() const { return feedback_; }

 private:
  static constexpr float COMMAND_AUTO_DT_SECONDS = 0.0F;

  LibXR::ErrorCode UpdateWithDt(float dt_seconds)
  {
    RefreshCommand();
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    if (!has_command_ ||
        (command_timeout_ms_ != 0U &&
         static_cast<uint32_t>(now - last_command_ms_) > command_timeout_ms_))
    {
      Stop();
      return LibXR::ErrorCode::OK;
    }

    command_mode_ = latest_command_.mode;
    if (command_mode_ == CommandMode::STOP)
    {
      RelaxWheels();
      return LibXR::ErrorCode::OK;
    }

    if (command_mode_ == CommandMode::WHEEL_TARGET_DELTA)
    {
      SetWheelTargets(latest_command_.left_target, latest_command_.right_target);
    }
    else if (command_mode_ == CommandMode::WHEEL_DUTY)
    {
      SetOpenLoopDuty(latest_command_.left_target, latest_command_.right_target);
    }
    else
    {
      Stop();
      return LibXR::ErrorCode::ARG_ERR;
    }

    const LibXR::ErrorCode result = UpdateWheels(dt_seconds);
    if (result != LibXR::ErrorCode::OK)
    {
      Stop();
    }
    return result;
  }

  LibXR::ErrorCode UpdateWheels(float dt_seconds)
  {
    const LibXR::ErrorCode left_result = left_motor_->Update(dt_seconds);
    const LibXR::ErrorCode right_result = right_motor_->Update(dt_seconds);
    CaptureFeedback();

    if (left_result != LibXR::ErrorCode::OK)
    {
      DisableWheels();
      return left_result;
    }
    if (right_result != LibXR::ErrorCode::OK)
    {
      DisableWheels();
      return right_result;
    }
    if (!HasActiveCommand())
    {
      DisableWheels();
      return LibXR::ErrorCode::OK;
    }
    return EnableWheels();
  }

  LibXR::ErrorCode EnableWheels()
  {
    const LibXR::ErrorCode left_result = left_motor_->Enable();
    if (left_result != LibXR::ErrorCode::OK)
    {
      DisableWheels();
      return left_result;
    }

    const LibXR::ErrorCode right_result = right_motor_->Enable();
    if (right_result != LibXR::ErrorCode::OK)
    {
      DisableWheels();
      return right_result;
    }

    return LibXR::ErrorCode::OK;
  }

  void DisableWheels()
  {
    left_motor_->Disable();
    right_motor_->Disable();
  }

  void RelaxWheels()
  {
    left_motor_->Relax();
    right_motor_->Relax();
    CaptureFeedback();
  }

  void SetWheelTargets(float left_target_delta, float right_target_delta)
  {
    left_motor_->SetTargetDelta(left_target_delta);
    right_motor_->SetTargetDelta(right_target_delta);
  }

  void SetOpenLoopDuty(float left_duty, float right_duty)
  {
    left_motor_->SetOpenLoopDuty(left_duty);
    right_motor_->SetOpenLoopDuty(right_duty);
  }

  bool HasActiveCommand() const
  {
    return left_motor_->HasActiveCommand() || right_motor_->HasActiveCommand();
  }

  void CaptureFeedback()
  {
    feedback_.left = left_motor_->GetFeedback();
    feedback_.right = right_motor_->GetFeedback();
  }

  float MeasureDtSeconds()
  {
    const LibXR::MicrosecondTimestamp now = LibXR::Timebase::GetMicroseconds();
    float dt_seconds = nominal_dt_seconds_;
    if (has_update_timestamp_)
    {
      dt_seconds = (now - last_update_timestamp_).ToSecondf();
    }
    last_update_timestamp_ = now;
    has_update_timestamp_ = true;
    return SanitizeDtSeconds(dt_seconds);
  }

  float SanitizeDtSeconds(float dt_seconds) const
  {
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F)
    {
      return nominal_dt_seconds_;
    }
    return std::min(dt_seconds, max_dt_seconds_);
  }

  float ResolveDtSeconds(float dt_seconds)
  {
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F)
    {
      return MeasureDtSeconds();
    }

    last_update_timestamp_ = LibXR::Timebase::GetMicroseconds();
    has_update_timestamp_ = true;
    return SanitizeDtSeconds(dt_seconds);
  }

  void RefreshCommand()
  {
    if (!command_sub_.Available())
    {
      return;
    }

    latest_command_ = command_sub_.GetData();
    command_sub_.StartWaiting();
    has_command_ = true;
    last_command_ms_ = LibXR::Timebase::GetMilliseconds();
  }

  static int CommandThunk(DifferentialChassis* self, int argc, char** argv)
  {
    if (self == nullptr)
    {
      return -1;
    }
    return self->HandleCommand(argc, argv);
  }

  static bool ParseFloat(const char* text, float& value)
  {
    if (text == nullptr || *text == '\0')
    {
      return false;
    }

    uint32_t index = 0U;
    float sign = 1.0F;
    if (text[index] == '+' || text[index] == '-')
    {
      sign = text[index] == '-' ? -1.0F : 1.0F;
      index++;
    }

    bool has_digit = false;
    bool has_decimal_point = false;
    float result = 0.0F;
    float decimal_scale = 0.1F;
    for (; text[index] != '\0'; index++)
    {
      const char character = text[index];
      if (character >= '0' && character <= '9')
      {
        has_digit = true;
        const float digit = static_cast<float>(character - '0');
        if (has_decimal_point)
        {
          result += digit * decimal_scale;
          decimal_scale *= 0.1F;
        }
        else
        {
          result = result * 10.0F + digit;
        }
        continue;
      }
      if (character == '.' && !has_decimal_point)
      {
        has_decimal_point = true;
        continue;
      }
      return false;
    }

    value = result * sign;
    return has_digit && std::isfinite(value);
  }

  static void PrintUsage()
  {
    LibXR::STDIO::Printf<
        "Usage: chassis feedback|relax|stop|enable|disable|target <left> "
        "<right> [dt_ms]|duty <left> <right> [dt_ms]\r\n">();
  }

  int HandleCommand(int argc, char** argv)
  {
    if (argc < 2 || argv == nullptr)
    {
      PrintUsage();
      return 0;
    }

    if (std::strcmp(argv[1], "feedback") == 0 || std::strcmp(argv[1], "fb") == 0)
    {
      PrintFeedback();
      return 0;
    }
    if (std::strcmp(argv[1], "relax") == 0)
    {
      Stop();
      LibXR::STDIO::Printf<"chassis relaxed\r\n">();
      return 0;
    }
    if (std::strcmp(argv[1], "stop") == 0)
    {
      Stop();
      LibXR::STDIO::Printf<"chassis stopped\r\n">();
      return 0;
    }
    if (std::strcmp(argv[1], "enable") == 0)
    {
      const LibXR::ErrorCode result = EnableWheels();
      LibXR::STDIO::Printf<"chassis enable: %d\r\n">(static_cast<int>(result));
      return result == LibXR::ErrorCode::OK ? 0 : -1;
    }
    if (std::strcmp(argv[1], "disable") == 0)
    {
      Stop();
      LibXR::STDIO::Printf<"chassis disabled\r\n">();
      return 0;
    }

    const bool is_target = std::strcmp(argv[1], "target") == 0;
    const bool is_duty = std::strcmp(argv[1], "duty") == 0;
    if (!is_target && !is_duty)
    {
      PrintUsage();
      return -1;
    }
    if (argc < 4 || argc > 5)
    {
      PrintUsage();
      return -1;
    }

    float left = 0.0F;
    float right = 0.0F;
    float dt_seconds = COMMAND_AUTO_DT_SECONDS;
    if (!ParseFloat(argv[2], left) || !ParseFloat(argv[3], right))
    {
      LibXR::STDIO::Printf<"chassis: invalid numeric argument\r\n">();
      return -1;
    }
    if (argc == 5)
    {
      float dt_ms = 0.0F;
      if (!ParseFloat(argv[4], dt_ms) || dt_ms <= 0.0F)
      {
        LibXR::STDIO::Printf<"chassis: invalid dt_ms\r\n">();
        return -1;
      }
      dt_seconds = dt_ms * 0.001F;
    }

    const LibXR::ErrorCode result = is_target ? SetDirectTargets(left, right, dt_seconds)
                                              : SetDirectDuty(left, right, dt_seconds);
    LibXR::STDIO::Printf<"chassis %s: %d\r\n">(argv[1], static_cast<int>(result));
    return result == LibXR::ErrorCode::OK ? 0 : -1;
  }

  LibXR::ErrorCode SetDirectTargets(float left, float right, float dt_seconds)
  {
    has_command_ = false;
    command_mode_ = CommandMode::WHEEL_TARGET_DELTA;
    SetWheelTargets(left, right);
    const LibXR::ErrorCode result = UpdateWheels(ResolveDtSeconds(dt_seconds));
    if (result != LibXR::ErrorCode::OK)
    {
      Stop();
    }
    return result;
  }

  LibXR::ErrorCode SetDirectDuty(float left, float right, float dt_seconds)
  {
    has_command_ = false;
    command_mode_ = CommandMode::WHEEL_DUTY;
    SetOpenLoopDuty(left, right);
    const LibXR::ErrorCode result = UpdateWheels(ResolveDtSeconds(dt_seconds));
    if (result != LibXR::ErrorCode::OK)
    {
      Stop();
    }
    return result;
  }

  void PrintFeedback() const
  {
    LibXR::STDIO::Printf<
        "left: delta=%d total=%d target=%.2f duty=%.3f mode=%s\r\n"
        "right: delta=%d total=%d target=%.2f duty=%.3f mode=%s\r\n">(
        static_cast<int>(feedback_.left.delta), static_cast<int>(feedback_.left.total),
        static_cast<double>(feedback_.left.target_delta),
        static_cast<double>(feedback_.left.duty),
        feedback_.left.closed_loop ? "closed" : "open",
        static_cast<int>(feedback_.right.delta), static_cast<int>(feedback_.right.total),
        static_cast<double>(feedback_.right.target_delta),
        static_cast<double>(feedback_.right.duty),
        feedback_.right.closed_loop ? "closed" : "open");
  }

  SimpleMotor* left_motor_ = nullptr;
  SimpleMotor* right_motor_ = nullptr;
  Feedback feedback_{};
  LibXR::Topic command_topic_;
  LibXR::Topic::ASyncSubscriber<Command> command_sub_;
  Command latest_command_{};
  LibXR::RamFS::File* command_file_ = nullptr;
  uint32_t command_timeout_ms_;
  uint32_t last_command_ms_ = 0U;
  LibXR::MicrosecondTimestamp last_update_timestamp_{};
  float nominal_dt_seconds_;
  float max_dt_seconds_;
  CommandMode command_mode_ = CommandMode::STOP;
  bool has_command_ = false;
  bool has_update_timestamp_ = false;
};
