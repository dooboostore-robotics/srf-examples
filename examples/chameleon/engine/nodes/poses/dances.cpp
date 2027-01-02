#include "engine/nodes/poses/dances.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace chameleon {

namespace {
constexpr double kLevel = 0.1235;  // m: the height it walks at

// beats: of the steps, a quarter note each. All of it again `times` times, and level at the end
Show dance(double beats_per_minute, int times, const std::string& tune, const std::string& chords, const std::vector<Step>& beats) {
  Show show;
  const std::array once{read_notes(tune, beats_per_minute), read_notes(chords, beats_per_minute)};
  for (int i = 0; i < times; ++i) {
    for (auto step : beats) step.seconds *= 60.0 / beats_per_minute, show.steps.push_back(step);
    for (std::size_t v = 0; v < 2; ++v) show.voices[v].insert(show.voices[v].end(), once[v].begin(), once[v].end());
  }
  show.steps.push_back({0.0, kLevel, 0.0, 0.0, 0.0});
  return show;
}

std::vector<Step> again(int times, const std::vector<Step>& steps) {
  std::vector<Step> all;
  for (int i = 0; i < times; ++i) all.insert(all.end(), steps.begin(), steps.end());
  return all;
}

std::vector<Step> after(std::initializer_list<std::vector<Step>> parts) {
  std::vector<Step> all;
  for (const auto& part : parts) all.insert(all.end(), part.begin(), part.end());
  return all;
}

// One arm of a show on the floor
struct Pose {
  double toward = 0.0;  // rad: 0 out to the side … pi/2 ahead, of the rear ones back
  double up = 0.0;      // rad: the forearm above level. 0.94: the upper arm is upright
  double hand = 0.0;    // rad: the hand above the forearm
  double open = 0.0;    // 0 … 1, the hand
};

Arms arms(const std::array<Pose, 4>& poses) {
  Arms all;
  for (std::size_t i = 0; i < 4; ++i) {
    const auto& [toward, up, hand, open] = poses[i];
    all[i] = {(i == 0 || i == 3 ? -1.0 : 1.0) * toward, 0.94 - up, -0.94, -hand, -0.010 + 0.0275 * open};
  }
  return all;
}

Show on_the_floor(double beats_per_minute, int times, const std::string& tune, const std::string& chords, std::array<Pose, 4> (*poses)(double beat)) {
  auto show = dance(beats_per_minute, times, tune, chords, {});
  show.steps.clear();
  show.arms = [=](double seconds) { return arms(poses(seconds * beats_per_minute / 60.0)); };
  return show;
}

double wave(double turns) { return std::sin(2.0 * std::numbers::pi * turns); }
bool odd(double beat) { return static_cast<int>(beat) % 2 != 0; }

// A wave runs out along every arm: forearm, then hand. Eight beats from arm to arm around the body, eight from the front to the back
std::array<Pose, 4> ripple(double beat) {
  static constexpr std::array around{0.0, 0.75, 0.25, 0.5}, back{0.0, 0.0, 0.5, 0.5};
  const bool circle = static_cast<int>(beat / 8.0) % 2 == 0;
  std::array<Pose, 4> all;
  for (std::size_t i = 0; i < 4; ++i) {
    const double turns = beat / 4.0 - (circle ? around : back)[i];
    all[i] = {0.55 + 0.25 * wave(beat / 8.0), 0.35 + 0.40 * wave(turns), 0.10 + 0.75 * wave(turns - 0.2), 0.5 + 0.5 * wave(turns - 0.4)};
  }
  return all;
}

// Crawl: one arm pulls back low while the other goes forward high. The rear ones kick, four times as fast
std::array<Pose, 4> swim(double beat) {
  const auto stroke = [](double turns) { return Pose{0.80 + 0.72 * wave(turns + 0.25), 0.22 + 0.50 * wave(turns - 0.5), 0.15 - 0.25 * wave(turns), 0.0}; };
  const auto kick = [](double turns) { return Pose{1.45, 0.05 + 0.20 * wave(turns), 0.20 * wave(turns - 0.2), 0.0}; };
  return {stroke(beat / 4.0), stroke(beat / 4.0 + 0.5), kick(beat), kick(beat + 0.5)};
}

// Ready, take off, and it flies through curves. At the end it lands
std::array<Pose, 4> superman(double beat) {
  if (beat >= 60.0) return {Pose{0.8, 0.94, 0.6, 1.0}, Pose{0.8, 0.94, 0.6, 1.0}, Pose{0.8, 0.94, 0.6, 1.0}, Pose{0.8, 0.94, 0.6, 1.0}};
  const double off = std::clamp((beat - 4.0) / 2.0, 0.0, 1.0), up = off * off * (3.0 - 2.0 * off);  // not all at once: four arms that jump take 3.2 A of each board
  const auto from = [up](double toward, const Pose& fly) { return Pose{toward + (fly.toward - toward) * up, -0.25 + (fly.up + 0.25) * up}; };
  const double curve = 0.30 * wave((beat - 4.0) / 16.0), air = 0.05 * wave(beat / 2.0);
  const bool both = beat < 20.0 || beat >= 44.0;  // in between with one fist
  return {from(0.3, {1.50, 0.25 + curve + air}), both ? from(0.3, {1.50, 0.25 - curve + air}) : Pose{0.1, -0.20}, from(0.6, {1.50, 0.22 + curve - air}), from(0.6, {1.50, 0.22 - curve - air})};
}

// All four are wings, the hands a little late
std::array<Pose, 4> bird(double beat) {
  const double turns = beat / 2.0;
  const Pose front{0.25 + 0.15 * wave(turns + 0.25), 0.28 + 0.50 * wave(turns), 0.60 * wave(turns - 0.15), 0.3}, rear{0.35, 0.28 + 0.40 * wave(turns - 0.2), 0.50 * wave(turns - 0.35), 0.3};
  return {front, front, rear, rear};
}

// Claws up, they snap with the music: the front ones, the rear ones, from side to side, and all at once
std::array<Pose, 4> crab(double beat) {
  const double open = beat - std::floor(beat) < 0.5 ? 1.0 : 0.0, side = 0.45 * wave(beat / 4.0);
  const int part = static_cast<int>(beat / 8.0) % 4;
  const Pose low{0.5, 0.05, 0.3, 0.0};
  const auto high = [&](double way) { return Pose{0.75 + way * side, 0.80, 0.50 + 0.25 * wave(beat / 2.0), open}; };
  if (part == 0) return {high(1), high(-1), low, low};
  if (part == 1) return {low, low, high(1), high(-1)};
  if (part == 2) return odd(beat / 2.0) ? std::array{high(0), low, high(0), low} : std::array{low, high(0), low, high(0)};
  return {high(1), high(1), high(1), high(1)};
}

// The feet stay where they are and a wave goes through the body: from the front to the back, from side to side, round and round, and up and down with a twist. Eight beats each
std::vector<Step> wiggle() {
  constexpr double kPart = 0.1;  // beats, of one step: small ones, or it jerks
  std::vector<Step> all;
  for (int i = 0; i < 320; ++i) {
    const double beat = i * kPart, in = std::fmod(beat, 8.0), much = std::min({1.0, in, 8.0 - in}), a = much * wave(beat / 4.0), late = much * wave(beat / 4.0 - 0.25);
    switch (static_cast<int>(beat / 8.0)) {
      case 0: all.push_back({kPart, kLevel + 0.025 * a, 0.0, 0.22 * late, 0.0}); break;
      case 1: all.push_back({kPart, kLevel + 0.025 * a, 0.22 * late, 0.0, 0.0}); break;
      case 2: all.push_back({kPart, kLevel, 0.20 * a, 0.20 * late, 0.0}); break;
      default: all.push_back({kPart, kLevel + 0.025 * a, 0.0, 0.0, 0.25 * late});
    }
  }
  return all;
}

Step walk(double beats, double ahead, double left, double turn) { return {beats, kLevel, 0.0, 0.0, 0.0, ahead, left, turn}; }
}  // namespace

double Show::seconds() const {
  double all = 0.0;
  for (const auto& note : voices[0]) all += note.seconds;
  return all;
}

std::vector<Note> read_notes(const std::string& text, double beats_per_minute) {
  std::vector<Note> notes;
  std::istringstream in(text);
  for (std::string one; std::getline(in, one, ',');) {
    std::size_t at = one.find_first_not_of(' ');
    const auto next = [&](char wanted) { return at < one.size() && one[at] == wanted ? ++at, true : false; };
    int part = 0;
    while (at < one.size() && std::isdigit(static_cast<unsigned char>(one[at]))) part = part * 10 + one[at++] - '0';
    const bool dotted = next('.');
    const auto key = at < one.size() ? std::string("c d ef g a b").find(one[at]) : std::string::npos;
    const bool rest = next('p');
    if (part == 0 || (!rest && (key == std::string::npos || one[at] == ' '))) throw std::invalid_argument("not a note: " + one);
    Note note{240.0 / beats_per_minute / part * (dotted ? 1.5 : 1.0), 0};
    if (!rest) {
      ++at;
      const int sharp = next('#') ? 1 : 0;
      if (at + 1 != one.size() || one[at] < '3' || one[at] > '7') throw std::invalid_argument("not a note: " + one);
      note.hertz = static_cast<int>(std::lround(440.0 * std::pow(2.0, (12 * (one[at] - '4') + static_cast<int>(key) + sharp - 9) / 12.0)));
    }
    notes.push_back(note);
  }
  return notes;
}

// The tunes are made for the chameleon, in the manner of K-pop: a short hook that comes back, four chords, a synthetic bass off the beat, a build-up before the drop. Four bars a line, in the same order above (tune) and below (bass)
const std::map<std::string, Show>& dances() {
  static const std::map<std::string, Show> all{
      {"retro", dance(124, 2,
          "8a5,16a5,16p,8c6,8a5,8p,8e5,8g5,8a5,8b5,16b5,16p,8d6,8b5,8p,8g5,8a5,8b5,8g5,16g5,16p,8b5,8g5,8p,8e5,8d5,8e5,8.a5,8.e5,8a5,4c6,4p,"
          "8a5,16a5,16p,8c6,8a5,8p,8c6,8d6,8e6,8.d6,8.b5,8d6,4g6,4d6,8e6,8e6,8p,8e6,8d6,8c6,8a5,8c6,8.a5,8.a5,8a5,4a5,4p",
          "8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8g3,8g4,8g3,16g4,16g4,8g3,8g4,8d4,8g4,8e3,8e4,8e3,16e4,16e4,8e3,8e4,8b3,8e4,8a3,8a4,8a3,16a4,16a4,8a3,8a4,8e4,8a4,"
          "8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8g3,8g4,8g3,16g4,16g4,8g3,8g4,8d4,8g4,8a3,8a4,8a3,16a4,16a4,8a3,8a4,8e4,8a4,8.a3,8.a3,8a3,4a3,4p",
          after({again(4, {{1, kLevel, 0.13, 0.0, 0.12}, {1, kLevel, -0.13, 0.0, -0.12}}), {walk(4, 0, 0, 1), walk(4, 0, 0, -1)},
                 again(4, {{1, 0.095, 0.0, 0.0, 0.0}, {1, 0.145, 0.0, 0.0, 0.0}}),
                 {{1, kLevel, 0.0, 0.14, 0.0}, {1, kLevel, 0.14, 0.0, 0.0}, {1, kLevel, 0.0, -0.14, 0.0}, {1, kLevel, -0.14, 0.0, 0.0}, {2, 0.10, 0.0, 0.0, 0.35}, {2, 0.15, 0.0, 0.0, -0.35}}}))},
      {"ballad", dance(168, 2,
          "8p,8e5,8g5,4.c6,8b5,8a5,8b5,4.g5,8p,8e5,8g5,4.a5,8g5,8e5,8d5,4.e5,"
          "8p,8a5,8c6,4.e6,8d6,8c6,8b5,4.d6,4c6,8b5,8c6,4a5,2b5,4p,"
          "4.e6,8d6,8c6,8d6,8e6,4.g6,4e6,4.d6,8c6,8b5,8c6,2a5,4c6,"
          "8a5,8c6,4f6,4e6,8d6,8e6,4d6,4b5,2.c6,4c6,2p",
          "8c4,8g4,8e4,8g4,8c5,8g4,8g4,8d5,8b4,8d5,8g5,8d5,8a4,8e5,8c5,8e5,8a5,8e5,8e4,8b4,8g4,8b4,8e5,8b4,"
          "8f4,8c5,8a4,8c5,8f5,8c5,8g4,8d5,8b4,8d5,8g5,8d5,8f4,8c5,8a4,8c5,8f5,8c5,8g4,8d5,8b4,8d5,8g5,8d5,"
          "8c4,8g4,8e4,8g4,8c5,8g4,8e4,8b4,8g4,8b4,8e5,8b4,8g4,8d5,8b4,8d5,8g5,8d5,8a4,8e5,8c5,8e5,8a5,8e5,"
          "8f4,8c5,8a4,8c5,8f5,8c5,8g4,8d5,8b4,8d5,8g5,8d5,8c4,8g4,8e4,8g4,8c5,8g4,4c4,2p",
          after({again(4, {{3, 0.11, 0.18, 0.0, 0.18}, {3, 0.145, -0.18, 0.0, -0.18}}), {walk(12, 0, 0, 1), walk(12, 0, 0, -1)}}))},
      {"band", dance(168, 2,
          "8e5,8g5,8a5,8a5,8p,8a5,8c6,8a5,8g5,8g5,8p,8g5,8a5,8g5,4e5,8e5,8g5,8a5,8a5,8p,8c6,8d6,8c6,4.d6,8b5,2g5,"
          "8.c6,8.c6,8c6,8d6,8c6,4a5,8.b5,8.b5,8b5,8d6,8b5,4g5,8a5,8a5,8c6,8d6,8e6,8d6,8c6,8d6,4e6,4e6,4e6,4p,"
          "4.a6,8g6,4e6,4d6,8e6,8g6,8p,8e6,8d6,8c6,4d6,8e6,8d6,8c6,8a5,8c6,8d6,8e6,8g6,4a6,4e6,4a6,4p",
          "8a3,8a3,8a3,8a3,8a3,8a3,8e4,8a4,8c3,8c3,8c3,8c3,8c3,8c3,8g3,8c4,8f3,8f3,8f3,8f3,8f3,8f3,8c4,8f4,8g3,8g3,8g3,8g3,8g3,8g3,8d4,8g4,"
          "8f3,8f3,8f3,8f3,8f3,8f3,8c4,8f4,8g3,8g3,8g3,8g3,8g3,8g3,8d4,8g4,8a3,8a3,8a3,8a3,8a3,8a3,8e4,8a4,8.e3,8.e3,8e3,4e3,4p,"
          "8a3,8a3,8a3,8a3,8a3,8a3,8e4,8a4,8c3,8c3,8c3,8c3,8c3,8c3,8g3,8c4,8f3,8f3,8f3,8f3,8f3,8f3,8c4,8f4,4a3,4e4,4a3,4p",
          after({again(8, {{1, kLevel, 0.0, 0.10, 0.0}, {1, kLevel, 0.0, -0.05, 0.0}}), {walk(4, 1, 0, 0), walk(4, -1, 0, 0), walk(4, 0, 0, 1), walk(4, 0, 0, -1)},
                 again(8, {{1, 0.11, 0.0, 0.0, 0.14}, {1, 0.11, 0.0, 0.0, -0.14}})}))},
      {"latin", dance(120, 2,
          "8e5,16a5,16a5,8p,8a5,8b5,8c6,8b5,8a5,8.c6,8.a5,8f5,4a5,8p,8f5,8g5,16c6,16c6,8p,8c6,8d6,8e6,8d6,8c6,8.b5,8.g#5,8b5,4e6,4p,"
          "8e6,16e6,16p,8e6,8c6,8a5,8c6,8e6,8p,8.f6,8.e6,8d6,4c6,4a5,8g5,8c6,8e6,8c6,8.d6,8.b5,8g5,8.a5,8.a5,8a5,4a5,4p",
          "8.a3,8.a4,8e4,8.a3,8.a4,8c5,8.f3,8.f4,8c4,8.f3,8.f4,8a4,8.c3,8.c4,8g3,8.c3,8.c4,8e4,8e3,8e3,8g#3,8g#3,8b3,8b3,8e4,8e4,"
          "8.a3,8.a4,8e4,8.a3,8.a4,8c5,8.f3,8.f4,8c4,8.f3,8.f4,8a4,8.g3,8.g4,8d4,8.g3,8.g4,8b4,8.a3,8.a3,8a3,4a3,4p",
          {walk(4, 0, 1, 0), {3, 0.09, 0.0, 0.18, 0.30}, {1, kLevel, 0.0, 0.0, 0.0}, walk(4, 0, -1, 0), {3, 0.09, 0.0, 0.18, -0.30}, {1, kLevel, 0.0, 0.0, 0.0},
           {2, 0.14, 0.16, 0.0, 0.30}, {2, 0.10, -0.16, 0.0, -0.30}, {2, 0.14, -0.16, 0.0, 0.30}, {2, 0.10, 0.0, 0.0, 0.0}, walk(4, 0, 0, 1), walk(4, 0, 0, -1)})},
      {"edm", dance(132, 2,
          "4c6,4b5,4a5,4g5,8a5,8a5,8a5,8a5,8b5,8b5,8b5,8b5,16c6,16c6,16c6,16c6,16c6,16c6,16c6,16c6,16d6,16d6,16d6,16d6,16d6,16d6,16d6,16d6,8.e6,8.e6,8e6,2p,"
          "16a5,16a6,16p,16a5,8a6,8e6,8g6,8e6,8d6,8e6,16f5,16f6,16p,16f5,8f6,8c6,8e6,8c6,8a5,8c6,16c6,16c7,16p,16c6,8c7,8g6,8b6,8g6,8e6,8g6,8.d6,8.b5,8g5,4a5,4p",
          "4f3,4f3,4f3,4f3,4g3,4g3,4g3,4g3,8a3,8a3,8a3,8a3,8a4,8a4,8a4,8a4,8.e3,8.e3,8e3,4e3,4p,"
          "8p,8a4,8p,8a4,8p,8a4,8p,8c5,8p,8f4,8p,8f4,8p,8f4,8p,8a4,8p,8c4,8p,8c4,8p,8c4,8p,8e4,8.g3,8.g3,8g3,4g3,4p",
          after({again(8, {{1, 0.11, 0.12, 0.0, 0.0}, {1, 0.11, -0.12, 0.0, 0.0}}), {walk(2, 0, 1, 0), walk(2, 0, -1, 0), walk(2, 0, 0, 1), walk(2, 0, 0, -1)},
                 again(4, {{1, 0.095, 0.0, 0.0, 0.10}, {1, 0.14, 0.0, 0.0, -0.10}})}))},
      {"wiggle", dance(100, 2,
          "8.e5,16e5,8p,8g5,8.a5,16g5,8e5,8d5,8.c5,16c5,8p,8d5,4.e5,8p,8.e5,16e5,8p,8g5,8.a5,16c6,8b5,8g5,8.d5,16d5,8p,8e5,4.g5,8p,"
          "16a5,16a5,8p,16a5,16a5,8p,8c6,8b5,8a5,8g5,16a5,16a5,8p,16a5,16a5,8p,8c6,8d6,8c6,8a5,16g5,16g5,8p,16g5,16g5,8p,8b5,8a5,8g5,8e5,8.d5,8.g5,8b5,4a5,4p",
          "8.a3,16a4,8p,8a4,8.a3,16a4,8e4,8a4,8.f3,16f4,8p,8f4,8.f3,16f4,8c4,8f4,8.c3,16c4,8p,8c4,8.c3,16c4,8g3,8c4,8.g3,16g4,8p,8g4,8.g3,16g4,8d4,8g4,"
          "8.a3,16a4,8p,8a4,8.a3,16a4,8e4,8a4,8.f3,16f4,8p,8f4,8.f3,16f4,8c4,8f4,8.c3,16c4,8p,8c4,8.c3,16c4,8g3,8c4,8.g3,8.g3,8g3,4g3,4p",
          wiggle())},
      {"ripple", on_the_floor(120, 2,
          "16a5,16c6,16e6,16a6,8g6,8e6,8p,8c6,8d6,8e6,16f5,16a5,16c6,16f6,8e6,8c6,8p,8a5,8b5,8c6,16e5,16g5,16c6,16e6,8d6,8c6,8p,8g5,8a5,8c6,16g5,16b5,16d6,16g6,8f6,8d6,8p,8b5,8d6,8b5",
          "4a3,8a4,8e5,4c5,8e5,8a4,4f3,8f4,8c5,4a4,8c5,8f4,4c3,8c4,8g4,4e4,8g4,8c4,4g3,8g4,8d5,4b4,8d5,8g4",
          ripple)},
      {"swim", on_the_floor(152, 1,
          "8d5,16d5,16p,8f5,8a5,8p,8a5,8g5,8f5,8.g5,8.f5,8d5,4f5,4p,8d5,16d5,16p,8f5,8a5,8p,8c6,8a#5,8a5,8.c6,8.a5,8g5,4a5,4p,"
          "4a#5,8a#5,8d6,4c6,4a#5,4c6,8c6,8e6,4d6,4c6,8d6,8p,8d6,8p,8d6,8d6,8e6,8e6,16e6,16e6,16e6,16e6,16e6,16e6,16e6,16e6,4a6,4p,"
          "8.d6,8.d6,8a5,8d6,8e6,4f6,8.e6,8.c6,8a5,4c6,8p,8c6,8d6,16d6,16d6,8f6,8d6,8g6,8f6,8d6,8f6,8.e6,8.c6,8g5,4a5,4p,"
          "8.d6,8.d6,8a5,8d6,8e6,4f6,8.e6,8.c6,8a5,4c6,8p,8c6,8d6,16d6,16d6,8f6,8d6,8g6,8f6,8d6,8f6,8.a6,8.g6,8e6,4d6,4p",
          "8.d3,16d3,8p,8d4,8d3,8p,8a3,8d4,8.a#3,16a#3,8p,8a#4,8a#3,8p,8f4,8a#4,8.d3,16d3,8p,8d4,8d3,8p,8a3,8d4,8.f3,16f3,8p,8f4,8f3,8p,8c4,8f4,"
          "8a#3,8a#4,8a#3,16a#4,16a#4,8a#3,8a#4,8f4,8a#4,8c3,8c4,8c3,16c4,16c4,8c3,8c4,8g3,8c4,8d3,8d3,8f3,8f3,8a3,8a3,8d4,8d4,8.a3,8.a3,8a3,4a3,4p,"
          "8d3,8d4,8d3,16d4,16d4,8d3,8d4,8a3,8d4,8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8a#3,8a#4,8a#3,16a#4,16a#4,8a#3,8a#4,8f4,8a#4,8c3,8c4,8c3,16c4,16c4,8c3,8c4,8g3,8c4,"
          "8d3,8d4,8d3,16d4,16d4,8d3,8d4,8a3,8d4,8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8a#3,8a#4,8a#3,16a#4,16a#4,8a#3,8a#4,8f4,8a#4,8.d3,8.d3,8d3,4d3,4p",
          swim)},
      {"superman", on_the_floor(126, 1,
          "8c5,8p,8c5,8p,8e5,8p,8g5,8p,16c5,16e5,16g5,16c6,16e5,16g5,16c6,16e6,16g5,16c6,16e6,16g6,4c7,8.e6,8.d6,8c6,4d6,8e6,8g6,8.e6,8.d6,8b5,4d6,4p,"
          "8.c6,8.b5,8a5,4b5,8c6,8d6,8.c6,8.d6,8e6,4d6,4p,8a5,16a5,16p,8c6,8a5,8p,8c6,8d6,8e6,8g5,16g5,16p,8b5,8g5,8p,8b5,8d6,8b5,"
          "8a5,16a5,16p,8c6,8a5,8p,8e6,8d6,8c6,8b5,8b5,8c6,8c6,8d6,8d6,4g6,8.g6,8.e6,8c6,4e6,8g6,8a6,8.g6,8.d6,8b5,4d6,4g6,"
          "8.e6,8.c6,8a5,4c6,8e6,8g6,8.f6,8.e6,8c6,4d6,8e6,8d6,8.c6,8.c6,8c6,4e6,4g6,2c7,2p",
          "4c3,4c3,4c3,4c3,8c3,8c3,8e3,8e3,8g3,8g3,8c4,8c4,8c3,8c4,8c3,16c4,16c4,8c3,8c4,8g3,8c4,8g3,8g4,8g3,16g4,16g4,8g3,8g4,8d4,8g4,"
          "8a3,8a4,8a3,16a4,16a4,8a3,8a4,8e4,8a4,8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8.f3,8.f4,8c4,8.f3,8.f4,8a4,8.g3,8.g4,8d4,8.g3,8.g4,8b4,"
          "8.a3,8.a4,8e4,8.a3,8.a4,8c5,8g3,8g3,8b3,8b3,8d4,8d4,8g4,8g4,8c3,8c4,8c3,16c4,16c4,8c3,8c4,8g3,8c4,8g3,8g4,8g3,16g4,16g4,8g3,8g4,8d4,8g4,"
          "8a3,8a4,8a3,16a4,16a4,8a3,8a4,8e4,8a4,8f3,8f4,8f3,16f4,16f4,8f3,8f4,8c4,8f4,8.c3,8.c3,8c3,4c3,4p,4c4,4c3,2p",
          superman)},
      {"bird", on_the_floor(92, 1,
          "8.e6,16c6,8b5,8a5,8p,8e5,8a5,8b5,8.c6,16b5,8g5,8e5,4p,8g5,8a5,8.a5,16c6,8e6,8c6,8p,8a5,8c6,8d6,8.b5,16d6,8g6,8d6,4e6,4p,"
          "8.e6,16c6,8b5,8a5,8p,8c6,8e6,8g6,8.g6,16e6,8d6,8b5,4p,8d6,8e6,16c6,16d6,16c6,16a5,8c6,8e6,8.d6,8.b5,8g5,2.a5,4p",
          "4f3,8f4,8c5,4a4,8c5,8f4,4e3,8e4,8b4,4g4,8b4,8e4,4a3,8a4,8e5,4c5,8e5,8a4,4g3,8g4,8d5,4b4,8d5,8g4,"
          "4f3,8f4,8c5,4a4,8c5,8f4,4e3,8e4,8b4,4g4,8b4,8e4,4g3,8g4,8d5,4b4,8d5,8g4,4a4,4e5,4a5,4p",
          bird)},
      {"crab", on_the_floor(138, 2,
          "16a5,16a5,8p,16a5,16a5,8p,8g5,8a5,8c6,8a5,16a5,16a5,8p,16a5,16a5,8p,8e5,8g5,4a5,16a5,16a5,8p,16a5,16a5,8p,8c6,8d6,8d#6,8d6,8.c6,8.a5,8g5,4a5,4p,"
          "8e6,8p,8e6,8p,8d6,8e6,8g6,8e6,8d6,8p,8d6,8p,8c6,8d6,8e6,8c6,16a5,16c6,16d6,16e6,8g6,8e6,16a5,16c6,16d6,16e6,8g6,8e6,8.a6,8.a6,8a6,4a5,4p",
          "8.a3,16a3,8p,8a4,8a3,8p,8e4,8a4,8.a3,16a3,8p,8a4,8a3,8p,8e4,8a4,8.f3,16f3,8p,8f4,8f3,8p,8c4,8f4,8.g3,16g3,8p,8g4,8g3,8p,8d4,8g4,"
          "8.a3,16a3,8p,8a4,8a3,8p,8e4,8a4,8.f3,16f3,8p,8f4,8f3,8p,8c4,8f4,8.c3,16c3,8p,8c4,8c3,8p,8g3,8c4,8.a3,8.a3,8a3,4a3,4p",
          crab)}};
  return all;
}

const Show& fanfare() {
  static const Show show = dance(112, 1, "16g5,16g5,16p,16g5,8c6,8e6,8d6,8c6,8d6,8e6,8.g6,8.e6,8c6,4g6,4p", "8c3,8c4,8c3,16c4,16c4,8c3,8c4,8g3,8c4,8.c3,8.c3,8c3,4c3,4p", {});
  return show;
}

}  // namespace chameleon
