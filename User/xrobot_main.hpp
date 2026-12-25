#pragma once

#include "BevyCamera.hpp"
#include "BevyGimbal.hpp"
#include "BevyReferee.hpp"
#include "CameraBase.hpp"
#include "libxr.hpp"
#include "thread.hpp"

namespace AutoAimRunConfig
{
// 与 bevy_robomaster_simulator config.toml 保持一致：1440x1080，垂直视场角 26.115 度，无畸变。
inline constexpr CameraTypes::CameraCalibration SimCameraCalibration{
    .native_width = 1440,
    .native_height = 1080,
    .fx = 2328.32,
    .fy = 2328.32,
    .cx = 720.0,
    .cy = 540.0,
    .distortion = {0.0, 0.0, 0.0, 0.0, 0.0},
};
}  // namespace AutoAimRunConfig

[[noreturn]] static inline void XRobotMain()
{
  static const BevyReferee::Param xr_referee_param = {
      .bullet_speed = 22.0f,
      .shooter_heat_limit = 240.0f,
      .shooter_cooling_value = 40.0f,
      .robot_id = 7,
      .robot_level = 1,
      .max_hp = 200,
      .chassis_power_limit = 45,
      .publish_period_ms = 100,
      .referee_robot_game_tp_name = "robot_game_ref",
  };
  static BevyReferee referee(xr_referee_param);

  static const BevyCameraSettings xr_camera_settings = {
      .meta_path = TalosIpc::SHM_PATH_META,
      .image_pool_path = TalosIpc::SHM_PATH_IMAGE_POOL,
      .gyro_topic = "gimbal_gyro",
      .accl_topic = "gimbal_accl",
      .quat_topic = "gimbal_quat",
  };
  static BevyCamera camera(AutoAimRunConfig::SimCameraCalibration, "gimbal",
                           xr_camera_settings);

  static const BevyGimbal::Param xr_gimbal_param = {
      .bullet_speed = 22.0f,
      .single_shot_heat = 10.0f,
      .shooter_heat_limit = 240.0f,
      .shooter_cooling_value = 40.0f,
      .max_fire_frequency_hz = 19.0f,
      .fire_delay_ms = 30.0f,
      .state_publish_period_ms = 10,
  };
  static BevyGimbal gimbal(camera.Shm(), xr_gimbal_param,
                           []() { return camera.NowSimUs(); });

  // 在这里接入你的 LibXR 自瞄模块：
  // - 输入订阅：相机 "gimbal"、惯导 "gimbal_gyro" / "gimbal_accl" / "gimbal_quat"、裁判 "host/robot_game_ref"
  // - 输出发布："host/target_euler"（BevyHostGimbalTarget）、"host/fire_notify"（BevyHostFireNotify）
  (void)referee;

  for (;;)
  {
    LibXR::Thread::Sleep(1000);
    gimbal.OnMonitor();
  }
}
