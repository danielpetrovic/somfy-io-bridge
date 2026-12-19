/*
   Ported from laberning/home_io_control (https://github.com/laberning/home_io_control),
   decisions_oneway.h (ADR 0127, ADR 0128), MIT License,
   Copyright (c) 2026-present Lars Berning and other contributors.
   See LICENSES/MIT-home_io_control.txt.

   The travel estimate of a one-way device and the rule that turns a slider
   value into one-way commands. Only the parts a light uses are ported; the
   tilt of a position frame is left out. The rules are unchanged.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace esphome {
namespace iohc {
namespace oneway {

// How often a moving estimate is published, in milliseconds.
static constexpr uint32_t TRAVEL_PUBLISH_INTERVAL_MS = 1000;
// A level from this up is nearer the open (on) end: a slider value without
// fade times goes to its nearer end.
static constexpr float NEARER_END_LEVEL = 0.5F;

// How long a full run takes in each direction. "Rise" is a run from level 0
// to level 1 (off to full) and "fall" the reverse. A zero duration is an
// instant run, never a division by zero.
struct TravelRates {
  uint32_t rise_ms{0};
  uint32_t fall_ms{0};
};

// What the bridge asks of an estimate.
struct TravelIntent {
  enum class Kind : uint8_t {
    STOP,     // freeze where the estimate is
    GO_TO,    // travel to `level` at the run rate and stop there
    JUMP_TO,  // be at `level` at once, as a dimmer does that obeys a position frame
  };
  Kind kind{Kind::STOP};
  float level{0.0F};

  static constexpr TravelIntent stop() { return {Kind::STOP, 0.0F}; }
  static constexpr TravelIntent go_to(float target) { return {Kind::GO_TO, std::clamp(target, 0.0F, 1.0F)}; }
  static constexpr TravelIntent jump_to(float target) { return {Kind::JUMP_TO, std::clamp(target, 0.0F, 1.0F)}; }
};

// The direction an estimate runs in (not RISING/FALLING: Arduino macros).
enum class TravelDirection : uint8_t { IDLE, UP, DOWN };

// The bridge's belief about a one-way device: a level it was at, and where it
// set out to go from there. Plain data with no clock inside.
struct TravelEstimate {
  float level{0.0F};       // level 0..1 at updated_ms
  float target{0.0F};      // where the run set out for; equals level when idle
  uint32_t updated_ms{0};  // millis() at which level held
};

// The level at `now`: moved towards the target at the rate of that
// direction, and no further than the target.
inline float travel_level_at(const TravelEstimate &estimate, const TravelRates &rates, uint32_t now) {
  // Unsigned subtraction keeps the elapsed time right across the millis() wrap.
  const uint32_t elapsed = now - estimate.updated_ms;
  if (estimate.target > estimate.level) {
    if (rates.rise_ms == 0)
      return estimate.target;
    const float level = estimate.level + (static_cast<float>(elapsed) / static_cast<float>(rates.rise_ms));
    return level > estimate.target ? estimate.target : level;
  }
  if (estimate.target < estimate.level) {
    if (rates.fall_ms == 0)
      return estimate.target;
    const float level = estimate.level - (static_cast<float>(elapsed) / static_cast<float>(rates.fall_ms));
    return level < estimate.target ? estimate.target : level;
  }
  return estimate.level;
}

inline TravelDirection travel_direction_at(const TravelEstimate &estimate, const TravelRates &rates, uint32_t now) {
  const float level = travel_level_at(estimate, rates, now);
  if (level < estimate.target)
    return TravelDirection::UP;
  if (level > estimate.target)
    return TravelDirection::DOWN;
  return TravelDirection::IDLE;
}

// The estimate as it stands at `now`, idle once the run has arrived.
inline TravelEstimate travel_settled(const TravelEstimate &estimate, const TravelRates &rates, uint32_t now) {
  const float level = travel_level_at(estimate, rates, now);
  if (level == estimate.target)
    return {level, level, now};
  return {level, estimate.target, now};
}

// The estimate after the bridge learns of an intent at `now`.
inline TravelEstimate travel_after(const TravelEstimate &estimate, const TravelRates &rates,
                                   const TravelIntent &intent, uint32_t now) {
  const float level = travel_level_at(estimate, rates, now);
  switch (intent.kind) {
    case TravelIntent::Kind::GO_TO:
      return {level, intent.level, now};
    case TravelIntent::Kind::JUMP_TO:
      return {intent.level, intent.level, now};
    case TravelIntent::Kind::STOP:
    default:
      return {level, level, now};
  }
}

// Whether a running estimate is due to be published again: its direction
// changed or it ended since the last publish, or a second has passed while it
// moves. Idle and unchanged is never due.
inline bool travel_publish_due(TravelDirection moving_now, TravelDirection published, uint32_t last_publish_ms,
                               uint32_t now, uint32_t interval_ms) {
  if (moving_now != published)
    return true;
  return moving_now != TravelDirection::IDLE && (now - last_publish_ms) >= interval_ms;
}

// What a one-way command of the light's own asks of its estimate
// (oneway_light_travel_intent_from_frame()): on and off are the ends, which a
// dimmer fades to; a position between the ends sets the level at once.
// `open_percent` is the 1W position (100 on, 0 off).
inline TravelIntent light_intent_for_position(float open_percent) {
  const float level = std::clamp(open_percent / 100.0F, 0.0F, 1.0F);
  if (level > 0.0F && level < 1.0F)
    return TravelIntent::jump_to(level);
  return TravelIntent::go_to(level);
}

// How a slider value reaches a one-way device (YAML `set_position:`).
enum class SliderWay : uint8_t {
  TIMED,  // on or off towards the value, then one stop when the estimate reaches it
  FRAME,  // one position frame carrying the value
};

// What to send for a slider value, and when to stop afterwards.
struct SliderPlan {
  enum class Send : uint8_t { NOTHING, OPEN, CLOSE, STOP, POSITION };
  Send send{Send::NOTHING};
  uint8_t position_percent{0};            // POSITION only: 0 fully on (open), 100 off (closed)
  std::optional<uint32_t> stop_after_ms;  // TIMED only: one stop this long after the command went out
};

// The command a slider value becomes, from the estimate as it is now
// (plan_oneway_slider() without the tilt). A value at an end sends the plain
// command and no stop; a value the estimate is already at sends a stop if it
// is moving and nothing if it is at rest.
inline SliderPlan plan_slider(const TravelEstimate &estimate, const TravelRates &rates, uint32_t now,
                              float requested, SliderWay way) {
  const float target = std::clamp(requested, 0.0F, 1.0F);
  SliderPlan plan;
  if (way == SliderWay::FRAME) {
    plan.send = SliderPlan::Send::POSITION;
    plan.position_percent = static_cast<uint8_t>(std::lround((1.0F - target) * 100.0F));
    return plan;
  }
  if (target >= 1.0F) {
    plan.send = SliderPlan::Send::OPEN;
    return plan;
  }
  if (target <= 0.0F) {
    plan.send = SliderPlan::Send::CLOSE;
    return plan;
  }
  const float level = travel_level_at(estimate, rates, now);
  const bool rising = target > level;
  const uint32_t run_ms = rising ? rates.rise_ms : rates.fall_ms;
  const auto stop_after_ms = static_cast<uint32_t>(std::lround(std::fabs(target - level) * static_cast<float>(run_ms)));
  if (stop_after_ms == 0) {
    // Nothing left to run: ask for a stop only while it is still moving.
    if (travel_direction_at(estimate, rates, now) != TravelDirection::IDLE)
      plan.send = SliderPlan::Send::STOP;
    return plan;
  }
  plan.send = rising ? SliderPlan::Send::OPEN : SliderPlan::Send::CLOSE;
  plan.stop_after_ms = stop_after_ms;
  return plan;
}

}  // namespace oneway
}  // namespace iohc
}  // namespace esphome
