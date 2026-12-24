#pragma once

// Local Bevy PnP armor plate dimensions fitted to armor_det_v9 on Bevy vehicle.glb
// (130.14 x 56.15 mm) without modifying shared QDU-Robomaster modules.
#define SMALL_ARMOR_HALF_WIDTH _UPSTREAM_SMALL_ARMOR_HALF_WIDTH
#define ARMOR_HALF_HEIGHT _UPSTREAM_ARMOR_HALF_HEIGHT
#include_next "AutoAimTypes.hpp"
#undef SMALL_ARMOR_HALF_WIDTH
#undef ARMOR_HALF_HEIGHT

namespace AutoAim
{
inline constexpr double SMALL_ARMOR_HALF_WIDTH = 0.06507;
inline constexpr double ARMOR_HALF_HEIGHT = 0.02808;
}  // namespace AutoAim
