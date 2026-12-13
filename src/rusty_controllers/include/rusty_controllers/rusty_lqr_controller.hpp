#ifndef RUSTY_LQR_CONTROLLER_HPP
#define RUSTY_LQR_CONTROLLER_HPP

#include "controller_interface/controller_interface.hpp"

namespace rusty_controller{

class RustyLQRController : public controller_interface::ControllerInterface
{
public: 
    RustyLQRController() = default;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure
        (const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate
        (const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate
        (const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::return_type update
    (const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
    std::vector<std::string> joint_names_;
    std::string interface_name_;
    
};

} // namespace rusty_controller
#endif  // RUSTY_LQR_CONTROLLER_HPP
