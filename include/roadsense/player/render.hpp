#pragma once

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

#include "roadsense/player/session.hpp"

namespace rs::player {

/// Player palette (BGR): warm paper background, dark ink, one colour per stage.
namespace colour {
inline const cv::Scalar kPaper{227, 238, 243};  // #F3EEE3
inline const cv::Scalar kInk{26, 29, 31};       // #1F1D1A
inline const cv::Scalar kFaint{190, 200, 206};
}  // namespace colour

/// Turbo colour map of depth: near = red, far = blue.
[[nodiscard]] cv::Vec3b depth_colour(float depth_m, float max_depth_m = 60.0F);

/// Camera image (converted to BGR) with the projected LiDAR points drawn as depth-coloured dots.
[[nodiscard]] cv::Mat draw_projection(const FrameResult& r, int point_px = 2);

/// Bird's-eye background, trajectory/ego colour and ring colour (BGR), set by the player theme.
struct BevPalette {
  cv::Scalar paper = colour::kPaper;
  cv::Scalar ink = colour::kInk;
  cv::Scalar faint = colour::kFaint;
};

struct BevOptions {
  int size_px = 480;
  double half_extent_m = 40.0;  // metres from the ego vehicle to the left / right edge
  BevPalette palette{};
};

/// Heading-up bird's-eye view around the vehicle: LiDAR points coloured by height, the whole
/// OXTS trajectory (driven part dark, rest faint), range rings and the camera field of view.
[[nodiscard]] cv::Mat draw_bird_eye(const Session& s, const FrameResult& r, bool filtered,
                                    const BevOptions& opts = {});

}  // namespace rs::player
