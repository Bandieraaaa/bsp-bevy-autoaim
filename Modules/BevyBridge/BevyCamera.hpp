#pragma once

#include <Eigen/Core>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "BevyBayer.hpp"
#include "CameraBase.hpp"
#include "TalosIpc.hpp"
#include "libxr_def.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "transform.hpp"

struct BevyCameraSettings
{
  std::string_view meta_path = TalosIpc::SHM_PATH_META;
  std::string_view image_pool_path = TalosIpc::SHM_PATH_IMAGE_POOL;
  std::string_view gyro_topic = "gimbal_gyro";
  std::string_view accl_topic = "gimbal_accl";
  std::string_view quat_topic = "gimbal_quat";
};

/**
 * @brief CameraBase driver backed by bevy_robomaster_simulator's talos-ipc shared memory.
 *
 * Reads synchronized (1440x1080 RGB8, PoseIndex::Gimbal..Camera) bundles, converts RGB8 to
 * 640x512 BayerRG8 according to the active SensorRoi, and publishes matching ROS-FLU IMU
 * samples strictly before releasing each frame to CameraFrameSync (LATEST_IMU).
 */
class BevyCamera : public CameraBase
{
 public:
  using ImuVector = Eigen::Matrix<float, 3, 1>;
  using ImuQuaternion = LibXR::Quaternion<float>;

  BevyCamera(const CameraTypes::CameraCalibration& calibration,
             std::string_view name = "gimbal",
             const BevyCameraSettings& settings = {
                 .meta_path = TalosIpc::SHM_PATH_META,
                 .image_pool_path = TalosIpc::SHM_PATH_IMAGE_POOL,
                 .gyro_topic = "gimbal_gyro",
                 .accl_topic = "gimbal_accl",
                 .quat_topic = "gimbal_quat",
             })
      : CameraBase(calibration, name, WhenPoolFull::DROP_FRAME),
        shm_(std::make_shared<TalosIpc::TalosShmClient>(
            std::string(settings.meta_path), std::string(settings.image_pool_path))),
        gyro_topic_(LibXR::Topic::CreateTopic<ImuVector>(
            std::string(settings.gyro_topic).c_str())),
        accl_topic_(LibXR::Topic::CreateTopic<ImuVector>(
            std::string(settings.accl_topic).c_str())),
        quat_topic_(LibXR::Topic::CreateTopic<ImuQuaternion>(
            std::string(settings.quat_topic).c_str())),
        software_roi_(CameraTypes::FullRoi(calibration))
  {
    StartCapture();
  }

  ~BevyCamera() override { StopCapture(); }

  std::shared_ptr<TalosIpc::TalosShmClient> Shm() const { return shm_; }

  uint64_t NowSimUs() const
  {
    const uint64_t now_steady = SteadyNowUs();
    std::lock_guard<std::mutex> lock(clock_mutex_);
    if (!has_sim_clock_)
    {
      return 0;
    }
    const uint64_t delta =
        now_steady >= sim_clock_steady_us_ ? (now_steady - sim_clock_steady_us_) : 0ULL;
    return sim_clock_us_ + std::min<uint64_t>(delta, 250000ULL);
  }

 private:
  static uint64_t SteadyNowUs()
  {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
  }
  static ImuQuaternion NormalizeQuat(const float q_wxyz[4])
  {
    const float w = q_wxyz[0];
    const float x = q_wxyz[1];
    const float y = q_wxyz[2];
    const float z = q_wxyz[3];
    const float n = std::sqrt(w * w + x * x + y * y + z * z);
    if (!std::isfinite(n) || n < 1e-6f)
    {
      return ImuQuaternion(1.0f, 0.0f, 0.0f, 0.0f);
    }
    return ImuQuaternion(w / n, x / n, y / n, z / n);
  }

  /// Body-frame angular velocity omega such that q_cur = q_prev * exp(0.5 * omega * dt).
  static ImuVector EstimateBodyGyro(const ImuQuaternion& q_prev,
                                    const ImuQuaternion& q_cur, float dt_s)
  {
    if (!std::isfinite(dt_s) || dt_s <= 1e-5f || dt_s > 0.2f)
    {
      return ImuVector::Zero();
    }
    const ImuQuaternion q_prev_conj(q_prev.w(), -q_prev.x(), -q_prev.y(), -q_prev.z());
    ImuQuaternion dq = q_prev_conj * q_cur;
    if (dq.w() < 0.0f)
    {
      dq = ImuQuaternion(-dq.w(), -dq.x(), -dq.y(), -dq.z());
    }
    const float vx = dq.x();
    const float vy = dq.y();
    const float vz = dq.z();
    const float vnorm = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (!std::isfinite(vnorm) || vnorm < 1e-7f)
    {
      return ImuVector::Zero();
    }
    const float angle = 2.0f * std::atan2(vnorm, dq.w());
    const float scale = angle / (vnorm * dt_s);
    return ImuVector(vx * scale, vy * scale, vz * scale);
  }

  void LogConnectInfo()
  {
    TalosIpc::CameraInfo info{};
    if (shm_->ReadCameraInfo(info))
    {
      XR_LOG_INFO(
          "%s: connected to Bevy talos-ipc (%ux%u fx=%.2f fy=%.2f cx=%.2f cy=%.2f)",
          Name().c_str(), info.width, info.height, info.fx, info.fy, info.cx, info.cy);
      const auto& cal = Calibration();
      if (info.width != cal.native_width || info.height != cal.native_height ||
          std::abs(info.fx - cal.fx) > 0.02 * cal.fx ||
          std::abs(info.fy - cal.fy) > 0.02 * cal.fy)
      {
        XR_LOG_WARN(
            "%s: CameraInfo mismatch vs config (%ux%u fx=%.2f fy=%.2f vs %ux%u fx=%.2f "
            "fy=%.2f)",
            Name().c_str(), info.width, info.height, info.fx, info.fy, cal.native_width,
            cal.native_height, cal.fx, cal.fy);
      }
    }
    else
    {
      XR_LOG_INFO("%s: connected to Bevy talos-ipc (CameraInfo not populated yet)",
                  Name().c_str());
    }
  }

  std::optional<LibXR::MicrosecondTimestamp> GrabFrame(ImageFrame& frame) override
  {
    while (CaptureRunning())
    {
      if (!shm_->IsConnected())
      {
        if (shm_->TryConnect())
        {
          logged_waiting_ = false;
          have_origin_ = false;
          have_prev_quat_ = false;
          LogConnectInfo();
        }
        else
        {
          if (!logged_waiting_)
          {
            XR_LOG_INFO("%s: waiting for Bevy talos-ipc shm (%s)...", Name().c_str(),
                        TalosIpc::SHM_PATH_META);
            logged_waiting_ = true;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
          continue;
        }
      }

      TalosIpc::ImageMeta img{};
      TalosIpc::PoseMeta poses[4]{};
      const uint8_t* rgb_ptr = nullptr;
      if (!shm_->TryReadSynchronizedFrame(img, poses, rgb_ptr))
      {
        if (!shm_->IsAlive())
        {
          XR_LOG_WARN("%s: Bevy talos-ipc session reset, reconnecting", Name().c_str());
          shm_->Disconnect();
          continue;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(500));
        continue;
      }

      if (img.width != Calibration().native_width ||
          img.height != Calibration().native_height)
      {
        XR_LOG_WARN("%s: skipping frame with unexpected size %ux%u", Name().c_str(),
                    img.width, img.height);
        continue;
      }

      CameraTypes::SensorRoi roi{};
      {
        std::lock_guard<std::mutex> lock(roi_mutex_);
        roi = software_roi_;
      }
      BevyBayer::RenderRgb8(rgb_ptr, img.width, roi, frame.data);
      frame.roi = roi;
      frame.frame_counter = ++counter_;

      uint64_t ts_us = 0;
      if (img.timestamp_ns < 1000000000000000ULL)
      {
        ts_us = img.timestamp_ns / 1000ULL;
        if (have_origin_ && ts_us <= last_ts_us_)
        {
          ts_us = last_ts_us_ + 1ULL;
        }
        have_origin_ = true;
      }
      else if (!have_origin_)
      {
        origin_ns_ = img.timestamp_ns;
        last_ts_us_ = 1000;
        have_origin_ = true;
        ts_us = last_ts_us_;
      }
      else
      {
        const uint64_t rel_us =
            img.timestamp_ns > origin_ns_ ? (img.timestamp_ns - origin_ns_) / 1000ULL : 0ULL;
        ts_us = rel_us > last_ts_us_ ? rel_us : (last_ts_us_ + 1ULL);
      }
      const float dt_s =
          have_prev_quat_ ? static_cast<float>(ts_us - last_ts_us_) * 1e-6f : 0.0f;
      last_ts_us_ = ts_us;

      {
        const uint64_t steady_us = SteadyNowUs();
        std::lock_guard<std::mutex> lock(clock_mutex_);
        sim_clock_us_ = ts_us;
        sim_clock_steady_us_ = steady_us;
        has_sim_clock_ = true;
      }

      ImuQuaternion quat =
          NormalizeQuat(poses[static_cast<std::size_t>(TalosIpc::PoseIndex::Gimbal)].quaternion);
      ImuVector gyro =
          have_prev_quat_ ? EstimateBodyGyro(prev_quat_, quat, dt_s) : ImuVector::Zero();
      // Body-frame proper gravity vector in ROS FLU: R_bw^T * (0, 0, 9.81).
      const float qw = quat.w(), qx = quat.x(), qy = quat.y(), qz = quat.z();
      ImuVector accl(9.81f * 2.0f * (qx * qz - qw * qy),
                     9.81f * 2.0f * (qy * qz + qw * qx),
                     9.81f * (1.0f - 2.0f * (qx * qx + qy * qy)));
      prev_quat_ = quat;
      have_prev_quat_ = true;

      // Publish synchronized IMU strictly before returning so LATEST_IMU picks it up.
      const LibXR::MicrosecondTimestamp timestamp(ts_us);
      gyro_topic_.Publish(gyro, timestamp);
      accl_topic_.Publish(accl, timestamp);
      quat_topic_.Publish(quat, timestamp);
      return timestamp;
    }
    return std::nullopt;
  }

  void ApplyRoi(const CameraTypes::SensorRoi& roi) override
  {
    std::lock_guard<std::mutex> lock(roi_mutex_);
    software_roi_ = roi;
  }

  std::shared_ptr<TalosIpc::TalosShmClient> shm_;
  LibXR::Topic gyro_topic_;
  LibXR::Topic accl_topic_;
  LibXR::Topic quat_topic_;
  std::mutex roi_mutex_;
  CameraTypes::SensorRoi software_roi_;

  mutable std::mutex clock_mutex_;
  bool has_sim_clock_{false};
  uint64_t sim_clock_us_{0};
  uint64_t sim_clock_steady_us_{0};

  // Capture thread only.
  bool logged_waiting_{false};
  bool have_origin_{false};
  bool have_prev_quat_{false};
  uint64_t origin_ns_{0};
  uint64_t last_ts_us_{0};
  uint32_t counter_{0};
  ImuQuaternion prev_quat_{1.0f, 0.0f, 0.0f, 0.0f};
};
