#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <thread>

#include "RefereeTypes.hpp"
#include "libxr.hpp"

namespace BevyRefereeTypes
{
enum class BevyLauncherRejectReason : uint8_t
{
  NONE = 0,
  DISABLED = 1,
  PENDING = 2,
  RATE_LIMIT = 3,
  HEAT_LIMIT = 4,
};

struct BevyLauncherState
{
  uint64_t update_time_us{0};
  uint64_t last_request_time_us{0};
  uint64_t last_fire_time_us{0};
  uint64_t next_fire_request_us{0};
  uint64_t pending_fire_time_us{0};
  uint64_t shot_count{0};
  float current_heat{0.0f};
  float heat_limit{0.0f};
  float cooling_rate{0.0f};
  float single_shot_heat{0.0f};
  float bullet_speed{0.0f};
  float max_fire_frequency_hz{0.0f};
  float fire_delay_s{0.0f};
  float min_fire_interval_s{0.0f};
  float current_fire_frequency_hz{0.0f};
  uint8_t launcher_enabled{1};
  uint8_t can_fire{0};
  uint8_t pending_fire{0};
  uint8_t last_reject_reason{0};
};

struct BevyLauncherShotEvent
{
  uint64_t shot_id{0};
  uint64_t request_time_us{0};
  uint64_t fire_time_us{0};
  uint64_t shot_interval_us{0};
  float bullet_speed{0.0f};
  float heat_before{0.0f};
  float heat_after{0.0f};
  float heat_limit{0.0f};
  float cooling_rate{0.0f};
  float single_shot_heat{0.0f};
  float fire_delay_s{0.0f};
  float min_fire_interval_s{0.0f};
};
}  // namespace BevyRefereeTypes

/**
 * @brief Linux/Bevy referee summary publisher mirroring WebotsReferee.
 *
 * Publishes `host/robot_game_ref` (Red 7 -> target Blue) and mirrors 17 mm heat and shot
 * events from `bevy_launcher/state` and `bevy_launcher/shot_event`.
 */
class BevyReferee
{
 public:
  struct Param
  {
    float bullet_speed = 22.0f;
    float shooter_heat_limit = 240.0f;
    float shooter_cooling_value = 40.0f;
    uint8_t robot_id = 7;
    uint8_t robot_level = 1;
    uint16_t max_hp = 200;
    uint16_t chassis_power_limit = 45;
    int publish_period_ms = 100;
    const char* referee_robot_game_tp_name = "robot_game_ref";
  };

  explicit BevyReferee(const Param& param = {
                           .bullet_speed = 22.0f,
                           .shooter_heat_limit = 240.0f,
                           .shooter_cooling_value = 40.0f,
                           .robot_id = 7,
                           .robot_level = 1,
                           .max_hp = 200,
                           .chassis_power_limit = 45,
                           .publish_period_ms = 100,
                           .referee_robot_game_tp_name = "robot_game_ref",
                       })
      : publish_period_ms_(std::max(1, param.publish_period_ms)),
        referee_domain_("host"),
        robot_game_referee_topic_(
            LibXR::Topic::CreateTopic<RefereeTypes::RobotGameRefereePack>(
                param.referee_robot_game_tp_name, &referee_domain_, true)),
        launcher_domain_("bevy_launcher"),
        launcher_state_topic_(
            LibXR::Topic::CreateTopic<BevyRefereeTypes::BevyLauncherState>(
                "state", &launcher_domain_, true)),
        launcher_shot_event_topic_(
            LibXR::Topic::CreateTopic<BevyRefereeTypes::BevyLauncherShotEvent>(
                "shot_event", &launcher_domain_, true))
  {
    summary_ = {};
    summary_.robot_status.robot_id = param.robot_id;
    summary_.robot_status.robot_level = param.robot_level;
    summary_.robot_status.remain_hp = param.max_hp;
    summary_.robot_status.max_hp = param.max_hp;
    summary_.robot_status.shooter_cooling_value =
        ClampToUint16(param.shooter_cooling_value);
    summary_.robot_status.shooter_heat_limit = ClampToUint16(param.shooter_heat_limit);
    summary_.robot_status.chassis_power_limit = param.chassis_power_limit;
    summary_.robot_status.power_gimbal_output = 1;
    summary_.robot_status.power_chassis_output = 1;
    summary_.robot_status.power_launcher_output = 1;
    summary_.launcher_data.bullet_type = BULLET_TYPE_17MM;
    summary_.launcher_data.launcherer_id = LAUNCHER_ID_17MM;
    summary_.launcher_data.bullet_speed = param.bullet_speed;

    auto state_cb = LibXR::Topic::Callback::Create(
        [](bool, BevyReferee* self, const LibXR::ConstRawData& data)
        {
          const auto* state =
              static_cast<const BevyRefereeTypes::BevyLauncherState*>(data.addr_);
          if (state == nullptr ||
              data.size_ != sizeof(BevyRefereeTypes::BevyLauncherState))
          {
            return;
          }
          std::lock_guard<std::mutex> lock(self->mutex_);
          self->summary_.launcher_17_heat = ClampToUint16(state->current_heat);
          self->summary_.robot_status.shooter_heat_limit =
              ClampToUint16(state->heat_limit);
          self->summary_.robot_status.shooter_cooling_value =
              ClampToUint16(state->cooling_rate);
        },
        this);
    launcher_state_topic_.RegisterCallback(state_cb);

    auto shot_cb = LibXR::Topic::Callback::Create(
        [](bool, BevyReferee* self, const LibXR::ConstRawData& data)
        {
          const auto* ev =
              static_cast<const BevyRefereeTypes::BevyLauncherShotEvent*>(data.addr_);
          if (ev == nullptr ||
              data.size_ != sizeof(BevyRefereeTypes::BevyLauncherShotEvent))
          {
            return;
          }
          RefereeTypes::RobotGameRefereePack snap{};
          {
            std::lock_guard<std::mutex> lock(self->mutex_);
            self->summary_.launcher_17_heat = ClampToUint16(ev->heat_after);
            self->summary_.launcher_data.bullet_type = BULLET_TYPE_17MM;
            self->summary_.launcher_data.launcherer_id = LAUNCHER_ID_17MM;
            self->summary_.launcher_data.bullet_speed = ev->bullet_speed;
            if (ev->shot_interval_us > 0)
            {
              const float hz = 1000000.0f / static_cast<float>(ev->shot_interval_us);
              self->summary_.launcher_data.bullet_freq = static_cast<uint8_t>(
                  std::clamp(std::lround(hz), 0L, 255L));
            }
            self->summary_.shot_seq = static_cast<uint16_t>(self->summary_.shot_seq + 1U);
            snap = self->summary_;
          }
          self->robot_game_referee_topic_.Publish(snap);
        },
        this);
    launcher_shot_event_topic_.RegisterCallback(shot_cb);

    // Publish initial snapshot immediately so ArmorDetector sees robot_id right away.
    robot_game_referee_topic_.Publish(summary_);

    running_.store(true);
    pub_thread_ = std::thread(
        [this]()
        {
          while (running_.load())
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(publish_period_ms_));
            if (!running_.load())
            {
              break;
            }
            RefereeTypes::RobotGameRefereePack snap{};
            {
              std::lock_guard<std::mutex> lock(mutex_);
              snap = summary_;
            }
            robot_game_referee_topic_.Publish(snap);
          }
        });
  }

  ~BevyReferee()
  {
    running_.store(false);
    if (pub_thread_.joinable())
    {
      pub_thread_.join();
    }
  }

  BevyReferee(const BevyReferee&) = delete;
  BevyReferee& operator=(const BevyReferee&) = delete;

 private:
  static constexpr uint8_t BULLET_TYPE_17MM = 1;
  static constexpr uint8_t LAUNCHER_ID_17MM = 1;

  static uint16_t ClampToUint16(float value)
  {
    if (!std::isfinite(value) || value <= 0.0f)
    {
      return 0;
    }
    return static_cast<uint16_t>(std::min(65535.0f, std::round(value)));
  }

  const int publish_period_ms_;
  LibXR::Topic::Domain referee_domain_;
  LibXR::Topic robot_game_referee_topic_;
  LibXR::Topic::Domain launcher_domain_;
  LibXR::Topic launcher_state_topic_;
  LibXR::Topic launcher_shot_event_topic_;

  std::mutex mutex_;
  RefereeTypes::RobotGameRefereePack summary_{};
  std::atomic<bool> running_{false};
  std::thread pub_thread_;
};
