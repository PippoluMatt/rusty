#ifndef RUSTY_CONTROLLERS__RUSTY_LQR_CONTROLLER_HPP_
#define RUSTY_CONTROLLERS__RUSTY_LQR_CONTROLLER_HPP_

#include <array>
#include <memory>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace rusty_controllers
{
class RustyLQRController final : public controller_interface::ChainableControllerInterface
{
public:
    RustyLQRController();
    ~RustyLQRController() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;

protected:
    std::vector<hardware_interface::CommandInterface::SharedPtr>
    on_export_reference_interfaces_list() override;
    std::vector<hardware_interface::StateInterface::SharedPtr> on_export_state_interfaces_list() override;
    controller_interface::return_type update_reference_from_subscribers(
        const rclcpp::Time &, const rclcpp::Duration &) override;
    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time &, const rclcpp::Duration &) override;

private:
    bool write_effort(const std::array<double, 2> & effort);
    bool read_wheels(std::array<double, 2> & position, std::array<double, 2> & velocity) const;
    void receive_imu(const sensor_msgs::msg::Imu & message);
    void publish_diagnostics();

    struct Impl;
    std::unique_ptr<Impl> data_;
};
}  // namespace rusty_controllers

#endif  // RUSTY_CONTROLLERS__RUSTY_LQR_CONTROLLER_HPP_
