#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "CameraTypes.hpp"

/// Converts a native RGB8 image into the 640x512 BayerRG8 frame expected by CameraBase.
namespace BevyBayer
{
/**
 * @brief Cut the ROI out of a native RGB8 image and sample it into 640x512 BayerRG8
 *        with RGGB parity (even-even R, odd-odd B, else G).
 *
 * Full view (scale == 2) averages the two same-colour pixels at native columns c and c+2,
 * matching WebotsBayer::Render so brightness stays identical across full-view and zoom.
 * Zoom (scale == 1) is a 1:1 crop.
 */
inline void RenderRgb8(const uint8_t* rgb, uint32_t native_width,
                       const CameraTypes::SensorRoi& roi, std::span<uint8_t> bayer)
{
  constexpr std::size_t RED = 0;
  constexpr std::size_t GREEN = 1;
  constexpr std::size_t BLUE = 2;
  const bool binned = roi.scale == 2;
  const auto native = [binned](uint32_t frame, uint32_t origin)
  { return binned ? origin + 4U * (frame / 2U) + frame % 2U : origin + frame; };

  for (uint32_t y = 0; y < CameraTypes::FRAME_HEIGHT; ++y)
  {
    const uint8_t* row =
        rgb + static_cast<std::size_t>(native(y, roi.y)) * native_width * 3U;
    uint8_t* out = bayer.data() + static_cast<std::size_t>(y) * CameraTypes::FRAME_WIDTH;
    for (uint32_t x = 0; x < CameraTypes::FRAME_WIDTH; ++x)
    {
      const std::size_t channel =
          (y % 2U == 0U) ? ((x % 2U == 0U) ? RED : GREEN)
                         : ((x % 2U == 0U) ? GREEN : BLUE);
      const std::size_t col = native(x, roi.x);
      if (binned)
      {
        const uint32_t a = row[col * 3U + channel];
        const uint32_t b = row[(col + 2U) * 3U + channel];
        out[x] = static_cast<uint8_t>((a + b + 1U) / 2U);
      }
      else
      {
        out[x] = row[col * 3U + channel];
      }
    }
  }
}
}  // namespace BevyBayer
