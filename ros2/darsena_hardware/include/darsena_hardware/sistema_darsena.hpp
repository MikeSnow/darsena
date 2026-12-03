// Hardware de ros2_control para Dársena (hito 16). Dársena aparece como un sistema de ros2_control, igual que el
// driver de UR o el de un robot real: los mismos ficheros de controladores valen para la simulación y el robot.
// Por dentro habla con la simulación por topics (Dársena no es un proceso ROS: está detrás del puente Zenoh):
//   read():  el último sensor_msgs/JointState de Dársena (posición, velocidad y esfuerzo de cada articulación);
//            con «espera_estado_s» > 0, espera hasta ese tiempo a uno más nuevo (lockstep: un estado por ciclo)
//   write(): las consignas de las interfaces de mando (posición, velocidad o esfuerzo) en /joint_commands, con el
//            sello del instante del ciclo (el tiempo simulado si use_sim_time), que Dársena usa para emparejar
#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace darsena_hardware
{
class SistemaDarsena : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void al_estado(const sensor_msgs::msg::JointState::SharedPtr m);

  std::vector<std::string> nombres_;
  std::vector<double> pos_, vel_, esf_;
  std::vector<double> c_pos_, c_vel_, c_esf_;
  std::vector<bool> tiene_pos_, tiene_vel_, tiene_esf_;
  std::string topic_mandos_ = "/joint_commands";
  std::string topic_estado_ = "/joint_states";
  double espera_estado_s_ = 0.0;

  rclcpp::Node::SharedPtr nodo_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr ejecutor_;
  std::thread hilo_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  std::mutex m_;
  std::condition_variable cv_;
  sensor_msgs::msg::JointState ultimo_;
  uint64_t recibidos_ = 0;
  uint64_t leidos_ = 0;
};
}  // namespace darsena_hardware
