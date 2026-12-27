// One axis: its parameters and the conversion between joint units (rad or m) and motor turns.
#pragma once
#include <cmath>
#include <string>

namespace robot_arm_hardware
{
struct AxisConfig
{
  std::string name;
  int can_id = 0;
  bool is_rail = false;
  double gear_ratio = 1.0;               // motor turns per output turn
  double travel_per_pinion_turn = 0.0;   // m, rail only
  double direction = 1.0;                // +1 or -1
  double zero_offset = 0.0;              // rad or m, added to the converted motor reading
  double lower = 0.0;                    // soft limits, rad or m
  double upper = 0.0;
  double max_velocity = 0.0;             // rad/s or m/s
  bool has_brake = false;

  double turns_per_unit() const
  {
    return is_rail ? gear_ratio / travel_per_pinion_turn : gear_ratio / (2.0 * M_PI);
  }
  double to_turns(double q) const {return direction * (q - zero_offset) * turns_per_unit();}
  double from_turns(double turns) const {return direction * turns / turns_per_unit() + zero_offset;}
  double rate_to_turns(double v) const {return direction * v * turns_per_unit();}
  double rate_from_turns(double turns) const {return direction * turns / turns_per_unit();}
  // Joint effort (Nm, or N for the rail) to motor torque and back, from equal power.
  double effort_to_motor(double e) const {return direction * e / (2.0 * M_PI * turns_per_unit());}
  double effort_from_motor(double t) const {return direction * t * 2.0 * M_PI * turns_per_unit();}
};
}  // namespace robot_arm_hardware
