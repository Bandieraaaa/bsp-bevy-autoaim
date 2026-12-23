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
 * @brief Bridges host/target_euler and host/fire_notify into Bevy's talos-ipc gimbal_cmd
 *        with a real 17 mm heat pool, fire-rate limit, fire delay, and consume-aware
 *        fire_advice latching so no shot pulse is lost to triple-buffer overwrites.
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
        fire_delay_us_(static_cast<uint64_t>(
            std::max(0.0f, param.fire_delay_ms) * 1000.0f)),
        min_fire_interval_us_(
            max_fire_frequency_hz_ > 0.0f
                ? static_cast<uint64_t>(1000000.0f / max_fire_frequency_hz_)
                : 0ULL),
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
    const uint64_t now_us = NowUs();
    last_update_us_ = now_us;
    last_state_pub_us_ = now_us;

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

    auto initial_state = BuildStateSnapshot();
    state_topic_.Publish(initial_state);

    running_.store(true);
    tick_thread_ = std::thread(
        [this]()
        {
          while (running_.load())
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            if (!running_.load())
            {
              break;
            }
            Tick();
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
    uint64_t cmds = 0;
    uint64_t nonfinite = 0;
    uint64_t shots = 0;
    float yaw_deg = 0.0f;
    float pitch_deg = 0.0f;
    float heat = 0.0f;
    bool valid = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cmds = cmd_count_;
      nonfinite = nonfinite_count_;
      shots = shot_count_;
      yaw_deg = last_yaw_deg_;
      pitch_deg = last_pitch_deg_;
      heat = current_heat_;
      valid = target_valid_;
    }
    XR_LOG_INFO(
        "BevyGimbal: cmds=%llu valid=%d yaw=%.2fdeg pitch=%.2fdeg shots=%llu "
        "heat=%.1f/%.1f nonfinite=%llu",
        static_cast<unsigned long long>(cmds), valid ? 1 : 0,
        static_cast<double>(yaw_deg), static_cast<double>(pitch_deg),
        static_cast<unsigned long long>(shots), static_cast<double>(heat),
        static_cast<double>(heat_limit_), static_cast<unsigned long long>(nonfinite));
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

  void CoolHeatLocked(uint64_t now_us)
  {
    if (now_us == 0)
    {
      return;
    }
    if (last_update_us_ == 0)
    {
      last_update_us_ = now_us;
      last_state_pub_us_ = now_us;
      return;
    }
    if (now_us <= last_update_us_)
    {
      return;
    }
    const float dt_s = static_cast<float>(now_us - last_update_us_) * 1e-6f;
    last_update_us_ = now_us;
    current_heat_ = std::max(0.0f, current_heat_ - cooling_rate_ * dt_s);
  }

  bool CanAcceptFireLocked(uint64_t now_us,
                           BevyRefereeTypes::BevyLauncherRejectReason& reason) const
  {
    if (pending_fire_)
    {
      reason = BevyRefereeTypes::BevyLauncherRejectReason::PENDING;
      return false;
    }
    if (min_fire_interval_us_ > 0 && now_us < next_fire_request_us_)
    {
      reason = BevyRefereeTypes::BevyLauncherRejectReason::RATE_LIMIT;
      return false;
    }
    if (heat_limit_ > 0.0f && current_heat_ + single_shot_heat_ >= heat_limit_)
    {
      reason = BevyRefereeTypes::BevyLauncherRejectReason::HEAT_LIMIT;
      return false;
    }
    reason = BevyRefereeTypes::BevyLauncherRejectReason::NONE;
    return true;
  }

  BevyRefereeTypes::BevyLauncherState BuildStateLocked(uint64_t now_us) const
  {
    BevyRefereeTypes::BevyLauncherRejectReason tmp{};
    BevyRefereeTypes::BevyLauncherState s{};
    s.update_time_us = now_us;
    s.last_request_time_us = last_request_us_;
    s.last_fire_time_us = last_fire_us_;
    s.next_fire_request_us = next_fire_request_us_;
    s.pending_fire_time_us = pending_fire_ ? pending_fire_time_us_ : 0ULL;
    s.shot_count = shot_count_;
    s.current_heat = current_heat_;
    s.heat_limit = heat_limit_;
    s.cooling_rate = cooling_rate_;
    s.single_shot_heat = single_shot_heat_;
    s.bullet_speed = bullet_speed_;
    s.max_fire_frequency_hz = max_fire_frequency_hz_;
    s.fire_delay_s = static_cast<float>(fire_delay_us_) * 1e-6f;
    s.min_fire_interval_s = static_cast<float>(min_fire_interval_us_) * 1e-6f;
    s.current_fire_frequency_hz = current_fire_frequency_hz_;
    s.launcher_enabled = 1U;
    s.can_fire = authoritative_launcher_ ? (can_fire_auth_ ? 1U : 0U)
                                         : (CanAcceptFireLocked(now_us, tmp) ? 1U : 0U);
    s.pending_fire = pending_fire_ ? 1U : 0U;
    s.last_reject_reason = static_cast<uint8_t>(last_reject_reason_);
    return s;
  }

  BevyRefereeTypes::BevyLauncherState BuildStateSnapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return BuildStateLocked(NowUs());
  }

  void PublishGimbalCmdLocked()
  {
    TalosIpc::GimbalCmd cmd{};
    cmd.timestamp_ns = TalosIpc::SystemNowNs();
    if (!target_valid_)
    {
      cmd.yaw_deg = 0.0f;
      cmd.pitch_deg = 0.0f;
      cmd.distance_m = -1.0f;
      cmd.fire_advice = 0U;
      cmd.yaw_vel_radps = 0.0f;
      cmd.pitch_vel_radps = 0.0f;
      in_flight_fire_ = false;
      fire_intent_ = false;
      latched_fire_ = false;
      shm_->PublishGimbalCmd(cmd);
      return;
    }

    uint8_t fire_advice = 0U;
    if (authoritative_launcher_)
    {
      fire_advice = (fire_intent_ || latched_fire_) ? 1U : 0U;
    }
    else
    {
      if (in_flight_fire_ && shm_->IsGimbalCmdConsumed())
      {
        in_flight_fire_ = false;
      }
      if (!in_flight_fire_ && pending_fire_pulses_ > 0U)
      {
        --pending_fire_pulses_;
        in_flight_fire_ = true;
      }
      fire_advice = in_flight_fire_ ? 1U : 0U;
    }

    cmd.yaw_deg = last_yaw_deg_;
    cmd.pitch_deg = last_pitch_deg_;
    cmd.distance_m = 3.0f;
    cmd.fire_advice = fire_advice;
    cmd.yaw_vel_radps = last_yaw_vel_radps_;
    cmd.pitch_vel_radps = last_pitch_vel_radps_;
    shm_->PublishGimbalCmd(cmd);
  }

  bool PromoteDueShotLocked(uint64_t now_us,
                            BevyRefereeTypes::BevyLauncherShotEvent& shot_ev)
  {
    if (!pending_fire_ || now_us < pending_fire_time_us_)
    {
      return false;
    }
    pending_fire_ = false;
    const uint64_t fire_time_us = pending_fire_time_us_;
    const uint64_t interval_us =
        last_fire_us_ > 0 && fire_time_us > last_fire_us_ ? (fire_time_us - last_fire_us_)
                                                           : 0ULL;
    last_fire_us_ = fire_time_us;
    if (interval_us > 0)
    {
      current_fire_frequency_hz_ = 1000000.0f / static_cast<float>(interval_us);
    }
    const float heat_before = current_heat_;
    current_heat_ += single_shot_heat_;
    ++shot_count_;
    ++pending_fire_pulses_;

    shot_ev.shot_id = shot_count_;
    shot_ev.request_time_us = pending_request_time_us_;
    shot_ev.fire_time_us = fire_time_us;
    shot_ev.shot_interval_us = interval_us;
    shot_ev.bullet_speed = bullet_speed_;
    shot_ev.heat_before = heat_before;
    shot_ev.heat_after = current_heat_;
    shot_ev.heat_limit = heat_limit_;
    shot_ev.cooling_rate = cooling_rate_;
    shot_ev.single_shot_heat = single_shot_heat_;
    shot_ev.fire_delay_s = static_cast<float>(fire_delay_us_) * 1e-6f;
    shot_ev.min_fire_interval_s = static_cast<float>(min_fire_interval_us_) * 1e-6f;
    return true;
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
      // Verified sign alignment: Bevy GimbalAimTarget(cmd.yaw_deg, -cmd.pitch_deg)
      // matches Aimer host/target_euler directly with zero flip or 90 deg offset.
      // Feedforward pit_dot is FLU nose-down positive; Bevy negates it.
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
    bool emit_shot = false;
    bool emit_state = false;
    BevyRefereeTypes::BevyLauncherShotEvent shot_ev{};
    BevyRefereeTypes::BevyLauncherState state{};

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (authoritative_launcher_)
      {
        fire_intent_ = request;
        if (request)
        {
          latched_fire_ = true;
          last_request_us_ = now_us;
        }
        PublishGimbalCmdLocked();
        return;
      }
      if (now_us == 0)
      {
        return;
      }
      CoolHeatLocked(now_us);
      emit_shot = PromoteDueShotLocked(now_us, shot_ev);
      if (emit_shot && target_valid_)
      {
        PublishGimbalCmdLocked();
      }
      if (request)
      {
        last_request_us_ = now_us;
        BevyRefereeTypes::BevyLauncherRejectReason reason{};
        if (CanAcceptFireLocked(now_us, reason))
        {
          pending_fire_ = true;
          pending_request_time_us_ = now_us;
          pending_fire_time_us_ = now_us + fire_delay_us_;
          next_fire_request_us_ = now_us + min_fire_interval_us_;
          last_reject_reason_ = BevyRefereeTypes::BevyLauncherRejectReason::NONE;
          emit_shot = PromoteDueShotLocked(now_us, shot_ev) || emit_shot;
          if (emit_shot && target_valid_)
          {
            PublishGimbalCmdLocked();
          }
        }
        else
        {
          last_reject_reason_ = reason;
        }
        emit_state = true;
      }
      if (emit_shot || emit_state)
      {
        state = BuildStateLocked(now_us);
      }
    }

    if (emit_shot)
    {
      shot_topic_.Publish(shot_ev);
    }
    if (emit_shot || emit_state)
    {
      state_topic_.Publish(state);
    }
  }

  void Tick()
  {
    TalosIpc::RuntimeState rt{};
    const bool has_rt = shm_->ReadRuntimeState(rt);
    const uint64_t now_us = NowUs();
    bool emit_shot = false;
    bool emit_state = false;
    BevyRefereeTypes::BevyLauncherShotEvent shot_ev{};
    BevyRefereeTypes::BevyLauncherState state{};

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_rt && rt.launcher_enabled != 0U)
      {
        authoritative_launcher_ = true;
        if (latched_fire_ && shm_->IsGimbalCmdConsumed())
        {
          latched_fire_ = false;
          if (!fire_intent_ && target_valid_)
          {
            PublishGimbalCmdLocked();
          }
        }
        current_heat_ = rt.current_heat;
        heat_limit_ = rt.heat_limit;
        cooling_rate_ = rt.cooling_rate;
        bullet_speed_ = rt.bullet_speed_mps;
        can_fire_auth_ = (rt.can_fire != 0U);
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
          shot_ev.fire_delay_s = static_cast<float>(fire_delay_us_) * 1e-6f;
          shot_ev.min_fire_interval_s = static_cast<float>(min_fire_interval_us_) * 1e-6f;
          emit_shot = true;
        }
        if (emit_shot || rt_now_us >= last_state_pub_us_ + state_publish_period_us_)
        {
          last_state_pub_us_ = rt_now_us;
          state = BuildStateLocked(rt_now_us > 0ULL ? rt_now_us : now_us);
          emit_state = true;
        }
      }
      else
      {
        if (now_us == 0)
        {
          return;
        }
        CoolHeatLocked(now_us);
        emit_shot = PromoteDueShotLocked(now_us, shot_ev);
        if (target_valid_ && (emit_shot || (in_flight_fire_ && shm_->IsGimbalCmdConsumed()) ||
                              (!in_flight_fire_ && pending_fire_pulses_ > 0U)))
        {
          PublishGimbalCmdLocked();
        }
        if (emit_shot || now_us - last_state_pub_us_ >= state_publish_period_us_)
        {
          last_state_pub_us_ = now_us;
          state = BuildStateLocked(now_us);
          emit_state = true;
        }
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
  const uint64_t fire_delay_us_;
  const uint64_t min_fire_interval_us_;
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

  uint64_t last_update_us_{0};
  uint64_t last_state_pub_us_{0};
  uint64_t last_request_us_{0};
  uint64_t last_fire_us_{0};
  uint64_t next_fire_request_us_{0};
  uint64_t pending_request_time_us_{0};
  uint64_t pending_fire_time_us_{0};
  uint64_t shot_count_{0};
  uint32_t pending_fire_pulses_{0};
  bool in_flight_fire_{false};
  bool authoritative_launcher_{false};
  bool fire_intent_{false};
  bool latched_fire_{false};
  bool can_fire_auth_{true};
  bool pending_fire_{false};
  float current_heat_{0.0f};
  float current_fire_frequency_hz_{0.0f};
  BevyRefereeTypes::BevyLauncherRejectReason last_reject_reason_{
      BevyRefereeTypes::BevyLauncherRejectReason::NONE};

  std::atomic<bool> running_{false};
  std::thread tick_thread_;
};
