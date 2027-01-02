#pragma once
// The dances, one for each kind of music, and the shows on the floor, where all four legs are arms. The chameleon has two buzzers, one on each OpenCR: the left one has the tune, the right one the bass
#include <array>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace chameleon {

struct Step { double seconds, height, roll, pitch, yaw, ahead = 0.0, left = 0.0, turn = 0.0; };  // s until the next one; m above the floor; rad; or it walks: the share of the top speed
struct Note { double seconds; int hertz; };  // 0 Hz: a rest
using Arms = std::array<std::array<double, 5>, 4>;  // FL, FR, RL, RR: rad, joint1 … joint4, and one finger, m
struct Show {
  std::vector<Step> steps;
  std::array<std::vector<Note>, 2> voices{};  // left, right
  std::function<Arms(double seconds)> arms{};  // it lies on the floor: where the arms are at this time
  [[nodiscard]] double seconds() const;        // of the music
};

const std::map<std::string, Show>& dances();  // on four feet: retro, ballad, band, latin, edm, wiggle. Lying: ripple, swim, superman, bird, crab
const Show& fanfare();                        // only the music: for the salute

// As in ringtones (RTTTL): 4c6 is a quarter of the octave 6, 8.f#5 a dotted eighth, 4p a rest. std::invalid_argument when it is not
std::vector<Note> read_notes(const std::string& text, double beats_per_minute);

}  // namespace chameleon
