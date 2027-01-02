#pragma once
// How far the body goes up, down and round while it stands: the walk controller keeps to it, and the web tab "Legs" gets it when it is registered
// Within it the body goes as far as the legs reach and nothing of it comes near the floor: most of all it tilts at 14 cm (about 40 degrees), at 20 cm by 6 degrees
namespace chameleon {

struct BodyLimits {
  double min_height = 0.06, max_height = 0.21;  // m, of the plate above the floor. Lower it lies on the floor, higher the legs are too short (joint2 turns by 90 degrees)
  double min_pitch = -0.70, max_pitch = 0.70;   // rad. Below 0 it looks up
  double min_roll = -0.55, max_roll = 0.55;
  double min_yaw = -0.44, max_yaw = 0.44;       // the plate over the feet
};

}  // namespace chameleon
