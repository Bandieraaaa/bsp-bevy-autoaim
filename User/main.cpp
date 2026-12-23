// Linux entry connecting LibXR auto-aim pipeline to bevy_robomaster_simulator via talos-ipc.
// Supports XR_RUN_SUMMARY, XR_SHOTS_TSV, and XR_EVAL_LOG for L0-L4 offline exam evaluation.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <thread>

#include "AutoAimTypes.hpp"
#include "BevyReferee.hpp"
#include "libxr.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "xrobot_main.hpp"

namespace
{
inline int64_t SteadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void AppendJsonFloat(std::string& out, double value, const char* fmt = "%.6f")
{
  if (!std::isfinite(value))
  {
    out += "null";
    return;
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), fmt, value);
  out += buf;
}

void AppendJsonU64(std::string& out, uint64_t value)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(value));
  out += buf;
}

void AppendJsonI64(std::string& out, int64_t value)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(value));
  out += buf;
}

void AppendJsonI32(std::string& out, int value)
{
  char buf[24];
  std::snprintf(buf, sizeof(buf), "%d", value);
  out += buf;
}

class RunSummary
{
 public:
  RunSummary(const std::string& camera, std::string path, const std::string& shots_path,
             const std::string& eval_log_path)
      : path_(std::move(path))
  {
    if (!eval_log_path.empty())
    {
      eval_file_ = std::fopen(eval_log_path.c_str(), "w");
    }

    Count<AutoAim::SyncedFrame>(
        camera + "_synced",
        [](RunSummary* s, const AutoAim::SyncedFrame& f)
        {
          const uint64_t sim_us = static_cast<uint64_t>(f.imu.timestamp_us);
          const int64_t now_ns = SteadyNowNs();
          s->synced_.fetch_add(1);
          s->sim_us_.store(sim_us);
          s->RecordSyncTimestamp(f.sequence, now_ns, sim_us);

          if (s->eval_file_ != nullptr)
          {
            std::string line;
            line.reserve(128);
            line += "{\"t\":\"s\",\"seq\":";
            AppendJsonU64(line, f.sequence);
            line += ",\"sim_us\":";
            AppendJsonU64(line, sim_us);
            line += ",\"cam_us\":";
            AppendJsonU64(line, static_cast<uint64_t>(f.camera_timestamp_us));
            line += ",\"roi\":[";
            AppendJsonU64(line, f.image->roi.x);
            line += ',';
            AppendJsonU64(line, f.image->roi.y);
            line += ',';
            AppendJsonU64(line, f.image->roi.scale);
            line += "]}\n";
            s->WriteEvalLine(line, false);
          }
        });

    Count<AutoAim::DetectedFrame>(
        camera + "_detected",
        [](RunSummary* s, const AutoAim::DetectedFrame& f)
        {
          s->detected_.fetch_add(1);
          s->armors_.fetch_add(static_cast<uint32_t>(f.armors.size()));
          if (s->eval_file_ != nullptr)
          {
            const uint64_t seq = f.synced.sequence;
            const uint64_t sim_us = static_cast<uint64_t>(f.synced.imu.timestamp_us);
            const int64_t lat_us = s->ComputeLatencyUs(seq, SteadyNowNs());
            std::string line;
            line.reserve(128 + f.armors.size() * 140);
            line += "{\"t\":\"d\",\"seq\":";
            AppendJsonU64(line, seq);
            line += ",\"sim_us\":";
            AppendJsonU64(line, sim_us);
            line += ",\"lat_us\":";
            AppendJsonI64(line, lat_us);
            line += ",\"enemy\":";
            AppendJsonI32(line, static_cast<int>(f.enemy));
            line += ",\"armors\":[";
            for (size_t i = 0; i < f.armors.size(); ++i)
            {
              if (i > 0)
              {
                line += ',';
              }
              const auto& a = f.armors[i];
              line += "{\"c\":";
              AppendJsonI32(line, static_cast<int>(a.color));
              line += ",\"n\":";
              AppendJsonI32(line, static_cast<int>(a.number));
              line += ",\"conf\":";
              AppendJsonFloat(line, static_cast<double>(a.confidence), "%.4f");
              line += ",\"bars\":";
              AppendJsonI32(line, static_cast<int>(a.lit_bars));
              line += ",\"pts\":[";
              for (size_t k = 0; k < 4; ++k)
              {
                if (k > 0)
                {
                  line += ',';
                }
                line += '[';
                AppendJsonFloat(line, static_cast<double>(a.corners[k].x), "%.2f");
                line += ',';
                AppendJsonFloat(line, static_cast<double>(a.corners[k].y), "%.2f");
                line += ']';
              }
              line += "]}";
            }
            line += "]}\n";
            s->WriteEvalLine(line, false);
          }
        });

    Count<AutoAim::TrackedFrame>(
        camera + "_tracked",
        [](RunSummary* s, const AutoAim::TrackedFrame& f)
        {
          s->tracked_.fetch_add(1);
          s->tracking_.fetch_add(f.target.tracking ? 1 : 0);
          if (s->eval_file_ != nullptr)
          {
            const uint64_t seq = f.detected.synced.sequence;
            const uint64_t sim_us =
                static_cast<uint64_t>(f.detected.synced.imu.timestamp_us);
            const int64_t lat_us = s->ComputeLatencyUs(seq, SteadyNowNs());
            const auto& tgt = f.target;
            std::string line;
            line.reserve(320);
            line += "{\"t\":\"k\",\"seq\":";
            AppendJsonU64(line, seq);
            line += ",\"sim_us\":";
            AppendJsonU64(line, sim_us);
            line += ",\"lat_us\":";
            AppendJsonI64(line, lat_us);
            line += ",\"trk\":";
            line += tgt.tracking ? "true" : "false";
            line += ",\"id\":";
            AppendJsonI32(line, static_cast<int>(tgt.id));
            line += ",\"n\":";
            AppendJsonI32(line, tgt.armors_num);
            line += ",\"pos\":[";
            AppendJsonFloat(line, tgt.position.x());
            line += ',';
            AppendJsonFloat(line, tgt.position.y());
            line += ',';
            AppendJsonFloat(line, tgt.position.z());
            line += "],\"vel\":[";
            AppendJsonFloat(line, tgt.velocity.x());
            line += ',';
            AppendJsonFloat(line, tgt.velocity.y());
            line += ',';
            AppendJsonFloat(line, tgt.velocity.z());
            line += "],\"yaw\":";
            AppendJsonFloat(line, tgt.yaw);
            line += ",\"vyaw\":";
            AppendJsonFloat(line, tgt.v_yaw);
            line += ",\"r1\":";
            AppendJsonFloat(line, tgt.radius_1);
            line += ",\"r2\":";
            AppendJsonFloat(line, tgt.radius_2);
            line += ",\"dz\":";
            AppendJsonFloat(line, tgt.dz);
            line += ",\"axis\":[";
            AppendJsonFloat(line, tgt.spin_axis.x());
            line += ',';
            AppendJsonFloat(line, tgt.spin_axis.y());
            line += ',';
            AppendJsonFloat(line, tgt.spin_axis.z());
            line += "]}\n";
            s->WriteEvalLine(line, false);
          }
        });

    Count<AutoAim::AimedFrame>(
        camera + "_aimed",
        [](RunSummary* s, const AutoAim::AimedFrame& f)
        {
          s->aimed_.fetch_add(1);
          s->control_.fetch_add(f.aim.control ? 1 : 0);
          s->fire_.fetch_add(f.aim.fire ? 1 : 0);
          if (s->eval_file_ != nullptr)
          {
            const uint64_t seq = f.tracked.detected.synced.sequence;
            const uint64_t sim_us =
                static_cast<uint64_t>(f.tracked.detected.synced.imu.timestamp_us);
            const int64_t lat_us = s->ComputeLatencyUs(seq, SteadyNowNs());
            std::string line;
            line.reserve(192);
            line += "{\"t\":\"a\",\"seq\":";
            AppendJsonU64(line, seq);
            line += ",\"sim_us\":";
            AppendJsonU64(line, sim_us);
            line += ",\"lat_us\":";
            AppendJsonI64(line, lat_us);
            line += ",\"ctrl\":";
            line += f.aim.control ? "true" : "false";
            line += ",\"fire\":";
            line += f.aim.fire ? "true" : "false";
            line += ",\"yaw\":";
            AppendJsonFloat(line, static_cast<double>(f.aim.yaw));
            line += ",\"pit\":";
            AppendJsonFloat(line, static_cast<double>(f.aim.pitch));
            line += ",\"face\":";
            AppendJsonI32(line, f.aim.plate);
            line += ",\"pt\":[";
            AppendJsonFloat(line, f.aim.aim_point.x());
            line += ',';
            AppendJsonFloat(line, f.aim.aim_point.y());
            line += ',';
            AppendJsonFloat(line, f.aim.aim_point.z());
            line += "]}\n";
            s->WriteEvalLine(line, false);
          }
        });

    if (!shots_path.empty())
    {
      shots_file_ = std::fopen(shots_path.c_str(), "w");
      if (shots_file_ != nullptr)
      {
        std::fputs("shot_id\trequest_time_us\tfire_time_us\tbullet_speed\n", shots_file_);
      }
    }
    auto on_shot = LibXR::Topic::Callback::Create(
        [](bool, RunSummary* s, const BevyRefereeTypes::BevyLauncherShotEvent& e)
        {
          s->shots_.fetch_add(1);
          if (s->shots_file_ != nullptr)
          {
            std::fprintf(s->shots_file_, "%llu\t%llu\t%llu\t%.3f\n",
                         static_cast<unsigned long long>(e.shot_id),
                         static_cast<unsigned long long>(e.request_time_us),
                         static_cast<unsigned long long>(e.fire_time_us),
                         static_cast<double>(e.bullet_speed));
            std::fflush(s->shots_file_);
          }
          if (s->eval_file_ != nullptr)
          {
            std::string line;
            line.reserve(160);
            line += "{\"t\":\"shot\",\"id\":";
            AppendJsonU64(line, e.shot_id);
            line += ",\"req_us\":";
            AppendJsonU64(line, e.request_time_us);
            line += ",\"fire_us\":";
            AppendJsonU64(line, e.fire_time_us);
            line += ",\"v\":";
            AppendJsonFloat(line, static_cast<double>(e.bullet_speed), "%.3f");
            line += ",\"hb\":";
            AppendJsonFloat(line, static_cast<double>(e.heat_before), "%.2f");
            line += ",\"ha\":";
            AppendJsonFloat(line, static_cast<double>(e.heat_after), "%.2f");
            line += ",\"hl\":";
            AppendJsonFloat(line, static_cast<double>(e.heat_limit), "%.2f");
            line += "}\n";
            s->WriteEvalLine(line, true);
          }
        },
        this);
    LibXR::Topic::CreateTopic<BevyRefereeTypes::BevyLauncherShotEvent>(
        "shot_event", &launcher_domain_, true)
        .RegisterCallback(on_shot);

    auto on_log = LibXR::Topic::Callback::Create(
        [](bool, RunSummary* s, const LibXR::ConstRawData& data)
        {
          const auto* log = static_cast<const LibXR::LogData*>(data.addr_);
          if (log != nullptr && log->level == LibXR::LogLevel::XR_LOG_LEVEL_ERROR)
          {
            s->errors_.fetch_add(1);
          }
        },
        this);
    if (auto log_handle = LibXR::Topic::Find("/xr/log"); log_handle != nullptr)
    {
      LibXR::Topic(log_handle).RegisterCallback(on_log);
    }

    writer_ = std::thread(
        [this]()
        {
          bool attached_cmd = false;
          int ticks = 0;
          int poll_attempts = 0;
          for (;;)
          {
            if (!attached_cmd && poll_attempts < 500)
            {
              ++poll_attempts;
              if (auto handle = LibXR::Topic::Find("target_euler", &host_domain_);
                  handle != nullptr)
              {
                auto on_cmd = LibXR::Topic::Callback::Create(
                    [](bool, RunSummary* s, const LibXR::ConstRawData& data)
                    {
                      if (data.addr_ == nullptr || data.size_ != sizeof(float) * 9)
                      {
                        return;
                      }
                      float cmd[9]{};
                      std::memcpy(cmd, data.addr_, sizeof(cmd));
                      bool finite = true;
                      for (float v : cmd)
                      {
                        if (!std::isfinite(v))
                        {
                          finite = false;
                          break;
                        }
                      }
                      if (!finite)
                      {
                        s->nonfinite_cmds_.fetch_add(1);
                      }
                      if (s->eval_file_ != nullptr)
                      {
                        uint64_t seq = 0;
                        uint64_t sim_us = 0;
                        int64_t lat_us = -1;
                        s->ReadLatestSync(SteadyNowNs(), seq, sim_us, lat_us);
                        std::string line;
                        line.reserve(220);
                        line += "{\"t\":\"cmd\",\"seq\":";
                        AppendJsonU64(line, seq);
                        line += ",\"sim_us\":";
                        AppendJsonU64(line, sim_us);
                        line += ",\"lat_us\":";
                        AppendJsonI64(line, lat_us);
                        line += ",\"pit\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[1]));
                        line += ",\"yaw\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[2]));
                        line += ",\"pdot\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[4]));
                        line += ",\"ydot\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[5]));
                        line += ",\"pddot\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[7]));
                        line += ",\"yddot\":";
                        AppendJsonFloat(line, static_cast<double>(cmd[8]));
                        line += ",\"finite\":";
                        line += finite ? "true" : "false";
                        line += "}\n";
                        s->WriteEvalLine(line, false);
                      }
                    },
                    this);
                LibXR::Topic(handle).RegisterCallback(on_cmd);
                attached_cmd = true;
              }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            ++ticks;
            if (ticks % 5 == 0)
            {
              Write();
            }
            if (ticks >= 50)
            {
              ticks = 0;
              FlushEval();
              std::printf(
                  "[bevy-summary] sim_s=%.3f synced=%u detected=%u armors=%u tracked=%u "
                  "tracking=%u aimed=%u control=%u fire=%u shots=%u nonfinite=%u errors=%u\n",
                  static_cast<double>(sim_us_.load()) * 1e-6, synced_.load(), detected_.load(),
                  armors_.load(), tracked_.load(), tracking_.load(), aimed_.load(),
                  control_.load(), fire_.load(), shots_.load(), nonfinite_cmds_.load(),
                  errors_.load());
              std::fflush(stdout);
            }
          }
        });
    writer_.detach();
  }

 private:
  struct SyncStamp
  {
    uint64_t seq = UINT64_MAX;
    int64_t wall_ns = 0;
    uint64_t sim_us = 0;
  };
  static constexpr size_t RING_SIZE = 1024;

  void RecordSyncTimestamp(uint64_t seq, int64_t wall_ns, uint64_t sim_us)
  {
    std::lock_guard<std::mutex> lock(ring_mutex_);
    sync_ring_[seq % RING_SIZE] = SyncStamp{seq, wall_ns, sim_us};
    latest_sync_seq_ = seq;
    latest_sync_wall_ns_ = wall_ns;
    latest_sync_sim_us_ = sim_us;
    has_sync_ = true;
  }

  int64_t ComputeLatencyUs(uint64_t seq, int64_t now_ns)
  {
    std::lock_guard<std::mutex> lock(ring_mutex_);
    const SyncStamp& s = sync_ring_[seq % RING_SIZE];
    if (s.seq != seq || now_ns < s.wall_ns)
    {
      return -1;
    }
    return (now_ns - s.wall_ns) / 1000;
  }

  void ReadLatestSync(int64_t now_ns, uint64_t& seq, uint64_t& sim_us, int64_t& lat_us)
  {
    std::lock_guard<std::mutex> lock(ring_mutex_);
    if (!has_sync_)
    {
      seq = 0;
      sim_us = 0;
      lat_us = -1;
      return;
    }
    seq = latest_sync_seq_;
    sim_us = latest_sync_sim_us_;
    lat_us = now_ns >= latest_sync_wall_ns_ ? (now_ns - latest_sync_wall_ns_) / 1000 : -1;
  }

  void WriteEvalLine(const std::string& line, bool force_flush)
  {
    std::lock_guard<std::mutex> lock(eval_mutex_);
    if (eval_file_ == nullptr)
    {
      return;
    }
    std::fwrite(line.data(), 1, line.size(), eval_file_);
    ++eval_buffered_;
    if (force_flush || eval_buffered_ >= 50)
    {
      std::fflush(eval_file_);
      eval_buffered_ = 0;
    }
  }

  void FlushEval()
  {
    std::lock_guard<std::mutex> lock(eval_mutex_);
    if (eval_file_ != nullptr)
    {
      std::fflush(eval_file_);
      eval_buffered_ = 0;
    }
  }

  template <typename Frame>
  void Count(const std::string& name, void (*fun)(RunSummary*, const Frame&))
  {
    struct Binding
    {
      RunSummary* self;
      void (*fun)(RunSummary*, const Frame&);
    };
    auto* binding = new Binding{this, fun};
    auto cb = LibXR::Topic::Callback::Create(
        [](bool, Binding* b, const Frame* frame)
        {
          if (frame != nullptr)
          {
            b->fun(b->self, *frame);
          }
        },
        binding);
    LibXR::Topic::CreateTopic<const Frame*>(name.c_str()).RegisterCallback(cb);
  }

  void Write()
  {
    if (path_.empty())
    {
      return;
    }
    const std::string tmp = path_ + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "w");
    if (f == nullptr)
    {
      return;
    }
    std::fprintf(f,
                 "{\"sim_time_s\": %.3f, \"synced\": %u, \"detected\": %u, \"armors\": %u, "
                 "\"tracked\": %u, \"tracking\": %u, \"aimed\": %u, \"control\": %u, "
                 "\"fire\": %u, \"shots\": %u, \"nonfinite_cmds\": %u, \"errors\": %u}\n",
                 static_cast<double>(sim_us_.load()) * 1e-6, synced_.load(), detected_.load(),
                 armors_.load(), tracked_.load(), tracking_.load(), aimed_.load(),
                 control_.load(), fire_.load(), shots_.load(), nonfinite_cmds_.load(),
                 errors_.load());
    std::fclose(f);
    std::rename(tmp.c_str(), path_.c_str());
  }

  const std::string path_;
  std::atomic<uint64_t> sim_us_{0};
  std::atomic<uint32_t> synced_{0}, detected_{0}, armors_{0}, tracked_{0}, tracking_{0},
      aimed_{0}, control_{0}, fire_{0}, shots_{0}, nonfinite_cmds_{0}, errors_{0};
  std::mutex ring_mutex_;
  SyncStamp sync_ring_[RING_SIZE]{};
  uint64_t latest_sync_seq_ = 0;
  int64_t latest_sync_wall_ns_ = 0;
  uint64_t latest_sync_sim_us_ = 0;
  bool has_sync_ = false;
  std::mutex eval_mutex_;
  std::FILE* eval_file_ = nullptr;
  int eval_buffered_ = 0;
  LibXR::Topic::Domain launcher_domain_{"bevy_launcher"};
  LibXR::Topic::Domain host_domain_{"host"};
  std::FILE* shots_file_ = nullptr;
  std::thread writer_;
};
}  // namespace

int main(int, char**)
{
  LibXR::PlatformInit();

  LibXR::Assert::RegisterFatalErrorCallback(LibXR::Assert::FatalCallback::Create(
      [](bool, void*, const char*, uint32_t)
      {
        std::fflush(stdout);
        std::_Exit(EXIT_FAILURE);
      },
      static_cast<void*>(nullptr)));

  const char* summary_path = std::getenv("XR_RUN_SUMMARY");
  const char* shots_path = std::getenv("XR_SHOTS_TSV");
  const char* eval_log_path = std::getenv("XR_EVAL_LOG");
  static RunSummary summary("gimbal", summary_path != nullptr ? summary_path : "",
                            shots_path != nullptr ? shots_path : "",
                            eval_log_path != nullptr ? eval_log_path : "");
  XROBOT_MAIN();
}
