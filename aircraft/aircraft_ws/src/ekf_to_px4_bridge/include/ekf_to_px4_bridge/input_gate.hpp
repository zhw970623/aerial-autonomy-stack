#pragma once
// T-02-01 mitigation: pure-function input gates for EKF->PX4 bridge samples.
//
// The ROS2 callback wraps these helpers; unit tests exercise them directly
// so we do not have to spin a full node + fake clock in gtest.

#include <cmath>
#include <cstdint>

namespace ekf_to_px4_bridge {

// All three position components finite (not NaN, not inf).
inline bool position_is_finite(double x, double y, double z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

// All four quaternion components finite.
inline bool quaternion_is_finite(double w, double x, double y, double z) {
  return std::isfinite(w) && std::isfinite(x) && std::isfinite(y) &&
         std::isfinite(z);
}

// Monotonic timestamp gate.  Returns true iff `current_us` strictly exceeds
// `last_us`.  Callers MUST update their cached last timestamp themselves
// (the helper stays pure to keep it unit-testable).
inline bool timestamp_is_monotonic(std::uint64_t current_us,
                                   std::uint64_t last_us) {
  return current_us > last_us;
}

// Stale-message gate.  `now_us` and `sample_us` are both microseconds on
// the ROS clock; returns true iff the sample is within `max_age_us` of now.
// Guards against PX4 consuming an arbitrarily old pose (T-02-01, Pitfall #1).
inline bool timestamp_is_fresh(std::uint64_t now_us,
                               std::uint64_t sample_us,
                               std::uint64_t max_age_us) {
  if (sample_us > now_us) {
    // Future-dated: accept (a small amount of clock slop is normal with
    // sim-time); reject only if the delta is absurd (> max_age_us into the
    // future).
    return (sample_us - now_us) <= max_age_us;
  }
  return (now_us - sample_us) <= max_age_us;
}

// Position covariance gate: diag elements must be positive and below a
// safety ceiling (default 100 m, matching "we would never fuse a pose with
// 10 m^2 sigma in flight").  Input is the three diag entries.
inline bool position_variance_ok(double var_x, double var_y, double var_z,
                                 double max_var = 100.0) {
  if (!std::isfinite(var_x) || !std::isfinite(var_y) || !std::isfinite(var_z)) {
    return false;
  }
  if (var_x < 0.0 || var_y < 0.0 || var_z < 0.0) {
    return false;
  }
  return (var_x <= max_var) && (var_y <= max_var) && (var_z <= max_var);
}

}  // namespace ekf_to_px4_bridge
