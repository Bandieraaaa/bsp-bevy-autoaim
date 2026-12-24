#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "BevyReferee.hpp"
#include "TalosIpc.hpp"
#include "libxr.hpp"
#include "logger.hpp"

/**
 * @brief Host gimbal command payload (9 floats) matching Aimer / WebotsGimbal.
 */
struct BevyHostGimbalTarget
{
  float rol{0.0f};
  float pit{0.0f};
  float yaw{0.0f};
  float rol_dot{0.0f};
  float pit_dot{0.0f};
  float yaw_dot{0.0f};
  float rol_ddot{0.0f};
  float pit_ddot{0.0f};
  float yaw_ddot{0.0f};
};
static_assert(sizeof(BevyHostGimbalTarget) == sizeof(float) * 9);

struct BevyHostFireNotify
{
  bool isfire{false};
};
static_assert(sizeof(BevyHostFireNotify) == 1);

/**
 * @brief Thin bridge from host/target_euler + host/fire_notify into Bevy talos-ipc
 *        gimbal_cmd, mirroring authoritative launcher telemetry from RuntimeState.
 */
class BevyGimbal
{
 public:
  struct Param
  {
    float bullet_speed = 22.0f;
    float single_shot_heat = 10.0f;
    float shooter_heat_limit = 240.0f;
    float shooter_cooling_value = 40.0f;
    float max_fire_frequency_hz = 20.0f;
    float fire_delay_ms = 30.0f;
    int state_publish_period_ms = 10;
  };

  BevyGimbal(std::shared_ptr<TalosIpc::TalosShmClient> shm,
             const Param& param = {
                 .bullet_speed = 22.0f,
                 .single_shot_heat = 10.0f,
                 .shooter_heat_limit = 240.0f,
                 .shooter_cooling_value = 40.0f,
                 .max_fire_frequency_hz = 20.0f,
                 .fire_delay_ms = 30.0f,
                 .state_publish_period_ms = 10,
             },
             std::function<uint64_t()> clock_us = {})
      : shm_(std::move(shm)),
        clock_us_(std::move(clock_us)),
        bullet_speed_(std::max(0.0f, param.bullet_speed)),
        single_shot_heat_(std::max(0.0f, param.single_shot_heat)),
        heat_limit_(std::max(0.0f, param.shooter_heat_limit)),
        cooling_rate_(std::max(0.0f, param.shooter_cooling_value)),
        max_fire_frequency_hz_(std::max(0.0f, param.max_fire_frequency_hz)),
        fire_delay_s_(std::max(0.0f, param.fire_delay_ms) * 1e-3f),
        min_fire_interval_s_(max_fire_frequency_hz_ > 0.0f ? 1.0f / max_fire_frequency_hz_ : 0.0f),
        state_publish_period_us_(
            static_cast<uint64_t>(std::max(1, param.state_publish_period_ms)) * 1000ULL),
        host_domain_("host"),
        target_topic_(FindRequiredTopic("target_euler", &host_domain_)),
        fire_topic_(FindRequiredTopic("fire_notify", &host_domain_)),
        launcher_domain_("bevy_launcher"),
        state_topic_(LibXR::Topic::CreateTopic<BevyRefereeTypes::BevyLauncherState>(
            "state", &launcher_domain_, true)),
        shot_topic_(LibXR::Topic::CreateTopic<BevyRefereeTypes::BevyLauncherShotEvent>(
            "shot_event", &launcher_domain_, true))
  {
    if (!shm_)
    {
      throw std::runtime_error("BevyGimbal requires a valid TalosShmClient");
    }

    auto target_cb = LibXR::Topic::Callback::Create(
        [](bool, BevyGimbal* self, const LibXR::ConstRawData& data)
        {
          if (data.addr_ == nullptr || data.size_ != sizeof(BevyHostGimbalTarget))
          {
            return;
          }
          BevyHostGimbalTarget target{};
          std::memcpy(&target, data.addr_, sizeof(target));
          self->HandleGimbalTarget(target);
        },
        this);
    target_topic_.RegisterCallback(target_cb);

    auto fire_cb = LibXR::Topic::Callback::Create(
        [](bool, BevyGimbal* self, const LibXR::ConstRawData& data)
        {
          if (data.addr_ == nullptr || data.size_ != sizeof(BevyHostFireNotify))
          {
            return;
          }
          BevyHostFireNotify notify{};
          std::memcpy(&notify, data.addr_, sizeof(notify));
          self->HandleFireRequest(notify.isfire);
        },
        this);
    fire_topic_.RegisterCallback(fire_cb);

    BevyRefereeTypes::BevyLauncherState initial_state{};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      initial_state = BuildStateLocked(NowUs());
    }
    state_topic_.Publish(initial_state);

    running_.store(true);
    tick_thread_ = std::thread(
        [this]()
        {
          while (running_.load())
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            if (running_.load())
            {
              Tick();
            }
          }
        });
  }

  ~BevyGimbal()
  {
    running_.store(false);
    if (tick_thread_.joinable())
    {
      tick_thread_.join();
    }
  }

  BevyGimbal(const BevyGimbal&) = delete;
  BevyGimbal& operator=(const BevyGimbal&) = delete;

  void OnMonitor()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    XR_LOG_INFO(
        "BevyGimbal: cmds=%llu valid=%d yaw=%.2fdeg pitch=%.2fdeg shots=%llu "
        "heat=%.1f/%.1f nonfinite=%llu",
        static_cast<unsigned long long>(cmd_count_), target_valid_ ? 1 : 0,
        static_cast<double>(last_yaw_deg_), static_cast<double>(last_pitch_deg_),
        static_cast<unsigned long long>(shot_count_), static_cast<double>(current_heat_),
        static_cast<double>(heat_limit_), static_cast<unsigned long long>(nonfinite_count_));
  }

 private:
  static constexpr float RAD_TO_DEG = 57.29577951308232f;

  static uint64_t SteadyNowUs()
  {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
  }

  uint64_t NowUs() const { return clock_us_ ? clock_us_() : SteadyNowUs(); }

  static LibXR::Topic FindRequiredTopic(const char* name, LibXR::Topic::Domain* domain)
  {
    auto handle = LibXR::Topic::Find(name, domain);
    if (handle == nullptr)
    {
      XR_LOG_ERROR("BevyGimbal required topic not found: %s", name);
      throw std::runtime_error("BevyGimbal required topic not found");
    }
    return LibXR::Topic(handle);
  }

  static bool IsFinite(const BevyHostGimbalTarget& t)
  {
    return std::isfinite(t.rol) && std::isfinite(t.pit) && std::isfinite(t.yaw) &&
           std::isfinite(t.rol_dot) && std::isfinite(t.pit_dot) &&
           std::isfinite(t.yaw_dot) && std::isfinite(t.rol_ddot) &&
           std::isfinite(t.pit_ddot) && std::isfinite(t.yaw_ddot);
  }

  BevyRefereeTypes::BevyLauncherState BuildStateLocked(uint64_t update_us) const
  {
    BevyRefereeTypes::BevyLauncherState s{};
    s.update_time_us = update_us;
    s.last_request_time_us = last_request_us_;
    s.last_fire_time_us = last_fire_us_;
    s.shot_count = shot_count_;
    s.current_heat = current_heat_;
    s.heat_limit = heat_limit_;
    s.cooling_rate = cooling_rate_;
    s.single_shot_heat = single_shot_heat_;
    s.bullet_speed = bullet_speed_;
    s.max_fire_frequency_hz = max_fire_frequency_hz_;
    s.fire_delay_s = fire_delay_s_;
    s.min_fire_interval_s = min_fire_interval_s_;
    s.current_fire_frequency_hz = current_fire_frequency_hz_;
    s.launcher_enabled = 1U;
    s.can_fire = can_fire_ ? 1U : 0U;
    s.last_reject_reason = static_cast<uint8_t>(last_reject_reason_);
    return s;
  }

  void PublishGimbalCmdLocked()
  {
    TalosIpc::GimbalCmd cmd{};
    cmd.timestamp_ns = TalosIpc::SystemNowNs();
    if (!target_valid_)
    {
      cmd.distance_m = -1.0f;
      fire_intent_ = false;
      latched_fire_ = false;
    }
    else
    {
      cmd.yaw_deg = last_yaw_deg_;
      cmd.pitch_deg = last_pitch_deg_;
      cmd.distance_m = 3.0f;
      cmd.fire_advice = (fire_intent_ || latched_fire_) ? 1U : 0U;
      cmd.yaw_vel_radps = last_yaw_vel_radps_;
      cmd.pitch_vel_radps = last_pitch_vel_radps_;
    }
    shm_->PublishGimbalCmd(cmd);
  }

  void HandleGimbalTarget(const BevyHostGimbalTarget& target)
  {
    if (!IsFinite(target))
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++nonfinite_count_;
      XR_LOG_WARN("BevyGimbal ignored non-finite host/target_euler");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    ++cmd_count_;
    if (std::abs(target.pit) < 1e-6f && std::abs(target.yaw) < 1e-6f &&
        std::abs(target.pit_dot) < 1e-6f && std::abs(target.yaw_dot) < 1e-6f)
    {
      target_valid_ = false;
      last_yaw_deg_ = 0.0f;
      last_pitch_deg_ = 0.0f;
      last_yaw_vel_radps_ = 0.0f;
      last_pitch_vel_radps_ = 0.0f;
    }
    else
    {
      target_valid_ = true;
      last_yaw_deg_ = target.yaw * RAD_TO_DEG;
      last_pitch_deg_ = target.pit * RAD_TO_DEG;
      last_yaw_vel_radps_ = target.yaw_dot;
      last_pitch_vel_radps_ = target.pit_dot;
    }
    PublishGimbalCmdLocked();
  }

  void HandleFireRequest(bool request)
  {
    const uint64_t now_us = NowUs();
    std::lock_guard<std::mutex> lock(mutex_);
    fire_intent_ = request;
    if (request)
    {
      latched_fire_ = true;
      last_request_us_ = now_us;
    }
    PublishGimbalCmdLocked();
  }

  void Tick()
  {
    TalosIpc::RuntimeState rt{};
    const bool has_rt = shm_->ReadRuntimeState(rt);
    bool emit_shot = false;
    bool emit_state = false;
    BevyRefereeTypes::BevyLauncherShotEvent shot_ev{};
    BevyRefereeTypes::BevyLauncherState state{};

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (latched_fire_ && shm_->IsGimbalCmdConsumed())
      {
        latched_fire_ = false;
        if (!fire_intent_ && target_valid_)
        {
          PublishGimbalCmdLocked();
        }
      }
      if (!has_rt || rt.launcher_enabled == 0U)
      {
        return;
      }

      current_heat_ = rt.current_heat;
      heat_limit_ = rt.heat_limit;
      cooling_rate_ = rt.cooling_rate;
      bullet_speed_ = rt.bullet_speed_mps;
      can_fire_ = (rt.can_fire != 0U);
      last_reject_reason_ =
          static_cast<BevyRefereeTypes::BevyLauncherRejectReason>(rt.last_reject_reason);

      const uint64_t rt_now_us = rt.timestamp_ns / 1000ULL;
      if (rt.shot_count > shot_count_)
      {
        shot_count_ = rt.shot_count;
        last_fire_us_ = rt.last_fire_time_ns / 1000ULL;
        if (rt.last_shot_interval_us > 0U)
        {
          current_fire_frequency_hz_ =
              1000000.0f / static_cast<float>(rt.last_shot_interval_us);
        }
        shot_ev.shot_id = shot_count_;
        shot_ev.request_time_us = last_request_us_;
        shot_ev.fire_time_us = last_fire_us_;
        shot_ev.shot_interval_us = rt.last_shot_interval_us;
        shot_ev.bullet_speed = bullet_speed_;
        shot_ev.heat_before = std::max(0.0f, current_heat_ - single_shot_heat_);
        shot_ev.heat_after = current_heat_;
        shot_ev.heat_limit = heat_limit_;
        shot_ev.cooling_rate = cooling_rate_;
        shot_ev.single_shot_heat = single_shot_heat_;
        shot_ev.fire_delay_s = fire_delay_s_;
        shot_ev.min_fire_interval_s = min_fire_interval_s_;
        emit_shot = true;
      }
      if (emit_shot || rt_now_us >= last_state_pub_us_ + state_publish_period_us_)
      {
        last_state_pub_us_ = rt_now_us;
        state = BuildStateLocked(rt_now_us > 0ULL ? rt_now_us : NowUs());
        emit_state = true;
      }
    }

    if (emit_shot)
    {
      shot_topic_.Publish(shot_ev);
    }
    if (emit_state)
    {
      state_topic_.Publish(state);
    }
  }

  std::shared_ptr<TalosIpc::TalosShmClient> shm_;
  std::function<uint64_t()> clock_us_;
  float bullet_speed_;
  const float single_shot_heat_;
  float heat_limit_;
  float cooling_rate_;
  const float max_fire_frequency_hz_;
  const float fire_delay_s_;
  const float min_fire_interval_s_;
  const uint64_t state_publish_period_us_;

  LibXR::Topic::Domain host_domain_;
  LibXR::Topic target_topic_;
  LibXR::Topic fire_topic_;
  LibXR::Topic::Domain launcher_domain_;
  LibXR::Topic state_topic_;
  LibXR::Topic shot_topic_;

  std::mutex mutex_;
  bool target_valid_{false};
  float last_yaw_deg_{0.0f};
  float last_pitch_deg_{0.0f};
  float last_yaw_vel_radps_{0.0f};
  float last_pitch_vel_radps_{0.0f};
  uint64_t cmd_count_{0};
  uint64_t nonfinite_count_{0};
  uint64_t last_state_pub_us_{0};
  uint64_t last_request_us_{0};
  uint64_t last_fire_us_{0};
  uint64_t shot_count_{0};
  bool fire_intent_{false};
  bool latched_fire_{false};
  bool can_fire_{true};
  float current_heat_{0.0f};
  float current_fire_frequency_hz_{0.0f};
  BevyRefereeTypes::BevyLauncherRejectReason last_reject_reason_{
      BevyRefereeTypes::BevyLauncherRejectReason::NONE};

  std::atomic<bool> running_{false};
  std::thread tick_thread_;
};
