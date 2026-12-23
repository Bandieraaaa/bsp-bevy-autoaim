#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include "BevyBayer.hpp"
#include "TalosIpc.hpp"

namespace
{
int failures = 0;

void Check(bool cond, const char* msg)
{
  if (!cond)
  {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    ++failures;
  }
}

void TestTripleBufferAndHandshake()
{
  const std::string meta_path = "/tmp/talos_ipc_test_meta";
  const std::string pool_path = "/tmp/talos_ipc_test_pool";
  ::unlink(meta_path.c_str());
  ::unlink(pool_path.c_str());

  int meta_fd = ::open(meta_path.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
  int pool_fd = ::open(pool_path.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
  Check(meta_fd >= 0 && pool_fd >= 0, "open temp shm files");
  Check(::ftruncate(meta_fd, sizeof(TalosIpc::ShmMetaRegion)) == 0, "size meta");
  Check(::ftruncate(pool_fd, TalosIpc::IMAGE_POOL_SIZE) == 0, "size pool");

  auto* meta = static_cast<TalosIpc::ShmMetaRegion*>(
      ::mmap(nullptr, sizeof(TalosIpc::ShmMetaRegion), PROT_READ | PROT_WRITE, MAP_SHARED,
             meta_fd, 0));
  auto* pool = static_cast<uint8_t*>(
      ::mmap(nullptr, TalosIpc::IMAGE_POOL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
             pool_fd, 0));
  ::close(meta_fd);
  ::close(pool_fd);
  Check(meta != MAP_FAILED && pool != MAP_FAILED, "mmap temp shm");

  std::memset(static_cast<void*>(meta), 0, sizeof(TalosIpc::ShmMetaRegion));
  meta->header.magic = TalosIpc::SHM_MAGIC;
  meta->header.version = TalosIpc::SHM_VERSION;
  meta->header.created_ns = 12345;
  meta->header.image_width = TalosIpc::IMAGE_WIDTH;
  meta->header.image_height = TalosIpc::IMAGE_HEIGHT;
  TalosIpc::InitTripleBuffer<TalosIpc::ImageTripleBuffer, TalosIpc::ImageMeta>(meta->image);
  for (int i = 0; i < 5; ++i)
  {
    TalosIpc::InitTripleBuffer<TalosIpc::PoseTripleBuffer, TalosIpc::PoseMeta>(
        meta->poses[i]);
  }
  TalosIpc::InitTripleBuffer<TalosIpc::GimbalTripleBuffer, TalosIpc::GimbalCmd>(
      meta->gimbal_cmd);

  meta->camera_info.width = 1440;
  meta->camera_info.height = 1080;
  meta->camera_info.fx = 2328.69;
  meta->camera_info.fy = 2328.69;

  TalosIpc::TalosShmClient client(meta_path, pool_path);
  Check(client.TryConnect(), "client connects");
  Check(client.IsAlive(), "client alive");

  TalosIpc::CameraInfo info{};
  Check(client.ReadCameraInfo(info) && std::abs(info.fx - 2328.69) < 1e-3,
        "read camera info");

  // Publish one synchronized image + 4 pose buffers.
  pool[0] = 42;
  for (int i = 0; i < 4; ++i)
  {
    TalosIpc::PoseMeta p{};
    p.frame_seq = 7;
    p.timestamp_ns = 9000000;
    p.quaternion[0] = 1.0f;
    p.position[0] = static_cast<float>(i);
    TalosIpc::TripleBufferProduce(meta->poses[i], p);
  }
  TalosIpc::ImageMeta im{};
  im.seq = 7;
  im.timestamp_ns = 9000000;
  im.width = TalosIpc::IMAGE_WIDTH;
  im.height = TalosIpc::IMAGE_HEIGHT;
  im.buffer_id = 0;
  TalosIpc::TripleBufferProduce(meta->image, im);

  TalosIpc::ImageMeta out_im{};
  TalosIpc::PoseMeta out_poses[4]{};
  const uint8_t* rgb_ptr = nullptr;
  Check(client.TryReadSynchronizedFrame(out_im, out_poses, rgb_ptr), "read sync frame");
  Check(out_im.seq == 7 && rgb_ptr != nullptr && rgb_ptr[0] == 42, "image content");
  Check(out_poses[0].frame_seq == 7 && out_poses[3].position[0] == 3.0f, "poses content");
  Check(!TalosIpc::TripleBufferHasNew(meta->image), "image consumed");
  for (int i = 0; i < 4; ++i)
  {
    Check(!TalosIpc::TripleBufferHasNew(meta->poses[i]), "pose buffer consumed");
  }

  // Publish gimbal cmd (including feedforward angular velocities) and verify Bevy-side consumption.
  TalosIpc::GimbalCmd cmd{};
  cmd.timestamp_ns = 123;
  cmd.yaw_deg = 12.5f;
  cmd.pitch_deg = -4.25f;
  cmd.distance_m = 3.0f;
  cmd.fire_advice = 1U;
  cmd.yaw_vel_radps = 1.75f;
  cmd.pitch_vel_radps = -0.625f;
  Check(client.PublishGimbalCmd(cmd), "publish gimbal cmd");
  Check(!client.IsGimbalCmdConsumed(), "cmd pending before consume");

  TalosIpc::GimbalCmd got{};
  Check(TalosIpc::TripleBufferConsume(meta->gimbal_cmd, got), "consume gimbal cmd");
  Check(std::abs(got.yaw_deg - 12.5f) < 1e-5f && std::abs(got.pitch_deg + 4.25f) < 1e-5f &&
            got.fire_advice == 1U && std::abs(got.yaw_vel_radps - 1.75f) < 1e-5f &&
            std::abs(got.pitch_vel_radps + 0.625f) < 1e-5f,
        "gimbal cmd roundtrip values");
  Check(client.IsGimbalCmdConsumed(), "cmd marked consumed");

  uint32_t gt_t = 99, gt_r = 99;
  Check(client.ReadGroundTruthCounts(gt_t, gt_r) && gt_t == 0 && gt_r == 0,
        "ground truth counts initially zero");

  // Verify RuntimeState telemetry roundtrip.
  meta->runtime_state.timestamp_ns = 999000000ULL;
  meta->runtime_state.following = 1U;
  meta->runtime_state.launcher_enabled = 1U;
  meta->runtime_state.can_fire = 1U;
  meta->runtime_state.last_reject_reason = 2U;
  meta->runtime_state.shot_count = 7U;
  meta->runtime_state.current_heat = 45.5f;
  meta->runtime_state.heat_limit = 240.0f;
  meta->runtime_state.cooling_rate = 40.0f;
  meta->runtime_state.bullet_speed_mps = 22.0f;
  meta->runtime_state.last_fire_time_ns = 888000000ULL;
  meta->runtime_state.last_shot_interval_us = 52000U;
  TalosIpc::RuntimeState rt_out{};
  Check(client.ReadRuntimeState(rt_out) && rt_out.launcher_enabled == 1U &&
            rt_out.can_fire == 1U && rt_out.last_reject_reason == 2U &&
            rt_out.shot_count == 7U && std::abs(rt_out.current_heat - 45.5f) < 1e-4f &&
            std::abs(rt_out.heat_limit - 240.0f) < 1e-4f &&
            std::abs(rt_out.cooling_rate - 40.0f) < 1e-4f &&
            std::abs(rt_out.bullet_speed_mps - 22.0f) < 1e-4f &&
            rt_out.last_fire_time_ns == 888000000ULL &&
            rt_out.last_shot_interval_us == 52000U,
        "runtime state telemetry roundtrip");

  ::munmap(pool, TalosIpc::IMAGE_POOL_SIZE);
  ::munmap(meta, sizeof(TalosIpc::ShmMetaRegion));
  ::unlink(meta_path.c_str());
  ::unlink(pool_path.c_str());
}

void TestBayerSampling()
{
  const uint32_t w = 1440;
  const uint32_t h = 1080;
  std::vector<uint8_t> rgb(static_cast<std::size_t>(w) * h * 3U, 0U);

  auto set_px = [&](uint32_t x, uint32_t y, uint8_t r, uint8_t g, uint8_t b)
  {
    const std::size_t idx = (static_cast<std::size_t>(y) * w + x) * 3U;
    rgb[idx + 0] = r;
    rgb[idx + 1] = g;
    rgb[idx + 2] = b;
  };

  // Scale 2 binning at roi=(80, 24, 2)
  set_px(80, 24, 100, 10, 20);
  set_px(82, 24, 104, 10, 20);  // avg R = 102
  set_px(81, 24, 10, 80, 20);
  set_px(83, 24, 10, 82, 20);   // avg G = 81
  set_px(80, 25, 10, 60, 20);
  set_px(82, 25, 10, 62, 20);   // avg G = 61
  set_px(81, 25, 10, 20, 200);
  set_px(83, 25, 10, 20, 204);  // avg B = 202

  std::vector<uint8_t> bayer(CameraTypes::FRAME_BYTES, 0U);
  BevyBayer::RenderRgb8(rgb.data(), w, {80, 24, 2}, bayer);
  Check(bayer[0] == 102, "scale2 R");
  Check(bayer[1] == 81, "scale2 G0");
  Check(bayer[CameraTypes::FRAME_WIDTH] == 61, "scale2 G1");
  Check(bayer[CameraTypes::FRAME_WIDTH + 1] == 202, "scale2 B");

  // Scale 1 crop at roi=(10, 20, 1)
  set_px(10, 20, 11, 22, 33);
  set_px(11, 20, 44, 55, 66);
  set_px(10, 21, 77, 88, 99);
  set_px(11, 21, 111, 122, 133);
  BevyBayer::RenderRgb8(rgb.data(), w, {10, 20, 1}, bayer);
  Check(bayer[0] == 11, "scale1 R");
  Check(bayer[1] == 55, "scale1 G0");
  Check(bayer[CameraTypes::FRAME_WIDTH] == 88, "scale1 G1");
  Check(bayer[CameraTypes::FRAME_WIDTH + 1] == 133, "scale1 B");
}

void TestAngleConvention()
{
  // Aimer FLU pitch is nose-up negative; Bevy receives cmd.pitch_deg directly and
  // negates it inside process_subscription. Ensure radians->degrees conversion preserves sign.
  constexpr float rad_to_deg = 57.29577951308232f;
  const float yaw_rad = 0.52359877f;     // +30 deg
  const float flu_pit_rad = 0.26179939f; // +15 deg nose-down
  Check(std::abs(yaw_rad * rad_to_deg - 30.0f) < 1e-3f, "yaw deg");
  Check(std::abs(flu_pit_rad * rad_to_deg - 15.0f) < 1e-3f, "pitch deg");
}
}  // namespace

int main()
{
  TestTripleBufferAndHandshake();
  TestBayerSampling();
  TestAngleConvention();
  if (failures == 0)
  {
    std::printf("PASS: all talos_ipc_test checks passed\n");
    return 0;
  }
  std::fprintf(stderr, "FAIL: %d check(s) failed\n", failures);
  return 1;
}
