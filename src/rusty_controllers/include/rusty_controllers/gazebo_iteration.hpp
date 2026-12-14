#ifndef RUSTY_CONTROLLERS__GAZEBO_ITERATION_HPP_
#define RUSTY_CONTROLLERS__GAZEBO_ITERATION_HPP_

#include <cstdint>

namespace rusty_controllers
{
// In-process timestamp for the single Gazebo world in the acceptance launch.
// The probe publishes it in PreUpdate before gz_ros2_control calls the controllers in PostUpdate.
void set_gazebo_iteration_stamp(int64_t stamp_ns) noexcept;
int64_t gazebo_iteration_stamp() noexcept;
// One simulator-boundary zero after unexpected interface release or failed activation.
void request_gazebo_effort_clear() noexcept;
bool take_gazebo_effort_clear() noexcept;
}  // namespace rusty_controllers

#endif  // RUSTY_CONTROLLERS__GAZEBO_ITERATION_HPP_
