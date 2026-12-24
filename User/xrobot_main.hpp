#pragma once

#include <memory>

#include "FilterParams.hpp"
#include "Aimer.hpp"
#include "ArmorDetector.hpp"
#include "ArmorTracker.hpp"
#include "BevyCamera.hpp"
#include "BevyGimbal.hpp"
#include "BevyReferee.hpp"
#include "CameraBase.hpp"
#include "CameraFrameSync.hpp"
#include "VisionPreview.hpp"
#include "libxr.hpp"
#include "thread.hpp"

namespace AutoAimRunConfig
{
static_assert(AutoAim::SMALL_ARMOR_HALF_WIDTH == 0.06507 &&
              AutoAim::ARMOR_HALF_HEIGHT == 0.02808);
static_assert(Vehicle::FilterParams{}.chassis.v_max == 5.5 &&
              Vehicle::FilterParams{}.chassis.a_max == 10.0 &&
              Vehicle::FilterParams{}.chassis.alpha_max == 25.0 &&
              Vehicle::FilterParams{}.q_a == 20.0 &&
              Vehicle::FilterParams{}.q_al == 2.0);
// Matches bevy_robomaster_simulator config.toml: 1440x1080, vertical FOV = 26.115 deg.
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

  static const FrameSyncSettings xr_camera_frame_sync_settings = {
      .mode = SyncMode::LATEST_IMU,
      .trigger_period_us = 4000,
      .offset_us = 0,
      .mcu_domain = "",
      .gyro_topic = "gimbal_gyro",
      .accl_topic = "gimbal_accl",
      .quat_topic = "gimbal_quat",
      .imu_axes = ImuAxes::X_FORWARD_Y_LEFT_Z_UP,
  };
  static CameraFrameSync camera_frame_sync(camera, xr_camera_frame_sync_settings);

  static const DetectorSettings xr_armor_detector_settings = {
      .camera_name = "gimbal",
      .model_dir = "models",
      .detector_model = "armor_det_v9_fp16.engine",
      .number_model = "armor_num_v1.onnx",
      .openvino_device = "CPU",
      .min_confidence = 0.4F,
      .nms_iou = 0.3F,
      .inflight = 1,
      .target_color = TargetColor::FROM_REFEREE,
  };
  static ArmorDetector armor_detector(xr_armor_detector_settings);

  static const TrackerSettings xr_armor_tracker_settings = {
      .camera_name = "gimbal",
      .mount_rotation_wxyz = {1.0, 0.0, 0.0, 0.0},
      .mount_translation = {0.0, 0.0, 0.0},
      .target_number = -1,
      .min_detect_s = 0.02,
      .max_temp_lost_s = 0.15,
      .outpost_max_temp_lost_s = 0.75,
      .off_hold_s = 0.2,
      .off_dead_s = 1.0,
      .latency_s = 0.011,
      .bullet_speed = 22.0,
      .select =
          {
              .observed_count_weight = 1.6,
              .distance_weight = 2.0,
              .area_weight = 1.2,
              .spin_weight = 0.8,
              .angle_weight = 2.0,
              .max_distance_m = 8.0,
              .distance_span_m = 7.5,
              .area_norm_px = 24000.0,
              .observed_count_norm = 4.0,
              .observed_count_tau_s = 0.009,
              .max_spin_rad_s = 8.0,
              .max_angle_rad = 0.3,
              .temp_lost_scale = 0.35,
              .switch_margin = 0.25,
          },
      .zoom =
          {
              .enabled = true,
              .enter_m = 6.0,
              .exit_m = 5.0,
              .lost_s = 0.1,
              .recenter_frac = 0.25,
              .edge_margin = 0.1,
              .min_move_s = 0.1,
          },
      .updates_per_frame = 2,
      .health = {.window_s = 0.05, .max_reject_ratio = 0.5, .max_residual_px = 3.0},
      .ego_accel_enabled = false,
      .ego_accel_lowpass_s = 0.05,
      .imu_offset_xyz = {0.0, 0.0, 0.0},
      .filter =
          {
              .sig_px = 0.8,
              .sig_g = 0.25,
              .q_g = 1e-5,
              .threshold = {15.0, 25.0, 30.0},
              .agile_q_a = 100.0,
              .agile_threshold = {10.0, 25.0, 30.0},
          },
  };
  static ArmorTracker armor_tracker(std::addressof(camera), xr_armor_tracker_settings);

  static const Aimer::Config xr_aimer_cfg = {
      .yaw_offset = 0.0,
      .pitch_offset = 0.0,
      .yaw_rate_threshold = 2.0,
      .yaw_rate_hysteresis = 0.3,
      .default_bullet_speed = 22.0,
      .min_valid_bullet_speed = 14.0,
      .referee_bullet_speed = true,
      .bullet_speed_window = 9,
      .bullet_speed_min_samples = 3,
      .max_valid_bullet_speed = 35.0,
      .bullet_speed_outlier_m_s = 0.5,
      .ballistic_drag_k = 0.02,
      .ballistic_integration_dt_s = 0.01,
      .ballistic_max_iterations = 16,
      .ballistic_min_elevation_deg = -20.0,
      .ballistic_max_elevation_deg = 35.0,
      .auto_fire = true,
      .system_latency_s = 0.011,
      .fire_delay_s = 0.03,
      .min_fire_threshold = 0.003,
      .max_fire_threshold = 0.05,
      .enable_mpc_plan = true,
      .mpc_fire_thresh = 0.015,
      .max_yaw_acc = 200.0,
      .q_yaw_pos = 9000000.0,
      .q_yaw_vel = 0.0,
      .r_yaw_acc = 1.0,
      .max_pitch_acc = 100.0,
      .q_pitch_pos = 9000000.0,
      .q_pitch_vel = 0.0,
      .r_pitch_acc = 1.0,
      .enable_runtime_log = true,
      .bullet_speed_log_delta = 0.05,
      .heat_log_delta = 1.0,
      .referee_topic = "robot_game_ref",
      .heat_aware_fire = false,
      .heat_fire_p_low = 0.55,
      .heat_fire_p_high = 0.85,
      .heat_fire_p_floor = 0.3,
      .heat_fire_relax_s = 0.5,
      .heat_fire_sigma_m = 0.01,
      .heat_fire_phase_sigma_rad_s = 0.7,
      .heat_fire_horizon_extra_s = 0.05,
      .heat_fire_shot_heat = 10.0,
      .heat_fire_min_interval_s = 0.05,
      .heat_fire_gimbal_error_gain = 0.65,
      .heat_fire_rate_bias_s = 0.01,
      .heat_fire_rate_spread_s = 0.01,
      .heat_fire_booting_sigma_m = 0.06,
      .heat_fire_suspect_sigma_m = 0.04,
      .referee_heat = true,
      .referee_heat_timeout_s = 0.5,
      .referee_heat_window_s = 0.15,
      .referee_heat_42mm = false,
      .referee_cooling_add_buff = false,
      .lead_calibration = false,
      .lead_calibration_batches = 5,
      .lead_calibration_max_adjust_s = 0.06,
      .lead_calibration_monitor_threshold_s = 0.003,
      .lead_calibration_monitor_batches = 3,
      .lead_calibration_max_distance_m = 4.0,
      .ignore_radial_velocity = false,
  };
  static Aimer aimer("gimbal", xr_aimer_cfg);

  static const PreviewSettings xr_preview_settings = {
      .camera_name = "gimbal",
      .port = 8080,
      .fresh_ms = 100,
      .bind_address = "0.0.0.0",
  };
  static VisionPreview preview(xr_preview_settings);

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

  for (;;)
  {
    camera.OnMonitor();
    camera_frame_sync.OnMonitor();
    armor_detector.OnMonitor();
    armor_tracker.OnMonitor();
    aimer.OnMonitor();
    gimbal.OnMonitor();
    LibXR::Thread::Sleep(1000);
  }
}

#define XROBOT_MAIN() ::XRobotMain()
