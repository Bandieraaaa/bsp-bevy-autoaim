#pragma once

// Local Bevy override of ArmorTracker/FilterParams.hpp tuned for S1-S4 (up to 1g,
// 45 rad/s^2, 8 m/s) without modifying shared QDU-Robomaster modules.
// Must be included before ArmorTracker.hpp so upstream FilterParams.hpp is marked #pragma once.
#define ChassisResponse _UpstreamChassisResponse
#define FilterParams _UpstreamFilterParams
#include_next "FilterParams.hpp"
#undef ChassisResponse
#undef FilterParams

namespace Vehicle
{
struct ChassisResponse
{
  double tau_v = 0.40, a_max = 10.0, v_max = 5.5, tau_w = 0.25, alpha_max = 48.0;
};

struct FilterParams
{
  RateMode mode = RateMode::AUTO;
  double sig_px = 0.8, gate_px = 30.0;
  double q_v = 0.02, q_a = 30.0, q_w = 0.2, q_al = 600.0, q_geom = 1e-6;
  double q_g = 1e-5, sig_g = 0.25;
  double tau_a = 0.6, tau_al = 0.25;
  double lost_after = 0.3, sat_frac = 1.5, v_key = 2.0, sig_scale = 1e-4, r0 = 0.22;
  double window = 0.3;
  double onset_spacing = 0.01;
  std::array<double, 3> threshold{15.0, 25.0, 30.0};
  std::array<double, 3> sig_step{10.0, 10.0, 45.0};
  double amb_margin = 6.0, max_wait = 0.05;
  double plateau_frac = 0.25, plateau_hold = 0.15, plateau_min_speed = 0.4, key_cv = 0.15;
  bool harmonic = false;
  double tau_mean = 1.5, fit_window = 6.0, fit_every = 0.2, min_r2 = 0.8, min_amp = 1.0,
         period_tol = 0.15;
  double hist_dt = 0.02;
  double period_min = 0.8, period_max = 3.0, period_step = 0.1;
  double delay0 = 0.0, sig_delay = 0.002, q_delay = 1e-9, delay_max = 0.01;
  ChassisResponse chassis;
  PlateShape shape = PROTOTYPE_SHAPE;
};

static_assert(sizeof(ChassisResponse) == sizeof(_UpstreamChassisResponse));
static_assert(sizeof(FilterParams) == sizeof(_UpstreamFilterParams));
}  // namespace Vehicle
