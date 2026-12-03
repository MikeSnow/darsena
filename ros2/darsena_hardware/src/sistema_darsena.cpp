#include "darsena_hardware/sistema_darsena.hpp"

#include <chrono>
#include <cmath>
#include <limits>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace darsena_hardware
{
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
constexpr double NADA = std::numeric_limits<double>::quiet_NaN();

hardware_interface::CallbackReturn SistemaDarsena::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto & p = info_.hardware_parameters;
  if (p.count("joint_commands_topic")) topic_mandos_ = p.at("joint_commands_topic");
  if (p.count("joint_states_topic")) topic_estado_ = p.at("joint_states_topic");
  if (p.count("espera_estado_s")) espera_estado_s_ = std::stod(p.at("espera_estado_s"));
  const auto n = info_.joints.size();
  pos_.assign(n, NADA);
  vel_.assign(n, 0.0);
  esf_.assign(n, 0.0);
  c_pos_.assign(n, NADA);
  c_vel_.assign(n, NADA);
  c_esf_.assign(n, NADA);
  tiene_pos_.assign(n, false);
  tiene_vel_.assign(n, false);
  tiene_esf_.assign(n, false);
  for (size_t i = 0; i < n; ++i) {
    nombres_.push_back(info_.joints[i].name);
    for (const auto & ci : info_.joints[i].command_interfaces) {
      tiene_pos_[i] = tiene_pos_[i] || ci.name == HW_IF_POSITION;
      tiene_vel_[i] = tiene_vel_[i] || ci.name == HW_IF_VELOCITY;
      tiene_esf_[i] = tiene_esf_[i] || ci.name == HW_IF_EFFORT;
    }
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SistemaDarsena::on_configure(const rclcpp_lifecycle::State &)
{
  // nodo propio con su ejecutor en un hilo: las suscripciones no dependen del bucle del controller_manager
  rclcpp::NodeOptions o;
  o.use_global_arguments(false).append_parameter_override("use_sim_time", true);
  nodo_ = std::make_shared<rclcpp::Node>("darsena_hardware_" + info_.name, o);
  pub_ = nodo_->create_publisher<sensor_msgs::msg::JointState>(topic_mandos_, rclcpp::QoS(10));
  sub_ = nodo_->create_subscription<sensor_msgs::msg::JointState>(
    topic_estado_, rclcpp::QoS(10), [this](const sensor_msgs::msg::JointState::SharedPtr m) { al_estado(m); });
  ejecutor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  ejecutor_->add_node(nodo_);
  hilo_ = std::thread([this]() { ejecutor_->spin(); });
  // espera al primer estado (hasta 10 s): las consignas iniciales parten de la posición real
  std::unique_lock<std::mutex> l(m_);
  if (!cv_.wait_for(l, std::chrono::seconds(10), [this]() { return recibidos_ > 0; })) {
    RCLCPP_WARN(nodo_->get_logger(), "sin %s de Dársena en 10 s: ¿está en marcha con el puente?", topic_estado_.c_str());
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SistemaDarsena::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (ejecutor_) ejecutor_->cancel();
  if (hilo_.joinable()) hilo_.join();
  sub_.reset();
  pub_.reset();
  nodo_.reset();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SistemaDarsena::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> s;
  for (size_t i = 0; i < nombres_.size(); ++i) {
    s.emplace_back(nombres_[i], HW_IF_POSITION, &pos_[i]);
    s.emplace_back(nombres_[i], HW_IF_VELOCITY, &vel_[i]);
    s.emplace_back(nombres_[i], HW_IF_EFFORT, &esf_[i]);
  }
  return s;
}

std::vector<hardware_interface::CommandInterface> SistemaDarsena::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> c;
  for (size_t i = 0; i < nombres_.size(); ++i) {
    if (tiene_pos_[i]) c.emplace_back(nombres_[i], HW_IF_POSITION, &c_pos_[i]);
    if (tiene_vel_[i]) c.emplace_back(nombres_[i], HW_IF_VELOCITY, &c_vel_[i]);
    if (tiene_esf_[i]) c.emplace_back(nombres_[i], HW_IF_EFFORT, &c_esf_[i]);
  }
  return c;
}

void SistemaDarsena::al_estado(const sensor_msgs::msg::JointState::SharedPtr m)
{
  {
    std::lock_guard<std::mutex> l(m_);
    ultimo_ = *m;
    ++recibidos_;
  }
  cv_.notify_all();
}

hardware_interface::return_type SistemaDarsena::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::unique_lock<std::mutex> l(m_);
  if (espera_estado_s_ > 0)
    cv_.wait_for(l, std::chrono::duration<double>(espera_estado_s_), [this]() { return recibidos_ > leidos_; });
  leidos_ = recibidos_;
  const auto & m = ultimo_;
  for (size_t k = 0; k < m.name.size(); ++k) {
    for (size_t i = 0; i < nombres_.size(); ++i) {
      if (m.name[k] != nombres_[i]) continue;
      if (k < m.position.size()) pos_[i] = m.position[k];
      if (k < m.velocity.size()) vel_[i] = m.velocity[k];
      if (k < m.effort.size()) esf_[i] = m.effort[k];
      // sin consigna todavía: la posición actual (para que nada salte al activar los controladores)
      if (tiene_pos_[i] && std::isnan(c_pos_[i])) c_pos_[i] = pos_[i];
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SistemaDarsena::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  sensor_msgs::msg::JointState m;
  m.header.stamp = time;
  for (size_t i = 0; i < nombres_.size(); ++i) {
    const double p = tiene_pos_[i] ? c_pos_[i] : NADA;
    const double v = tiene_vel_[i] ? c_vel_[i] : NADA;
    const double e = tiene_esf_[i] ? c_esf_[i] : NADA;
    if (std::isnan(p) && std::isnan(v) && std::isnan(e)) continue;
    m.name.push_back(nombres_[i]);
    m.position.push_back(p);
    m.velocity.push_back(v);
    m.effort.push_back(e);
  }
  if (!m.name.empty() && pub_) pub_->publish(m);
  return hardware_interface::return_type::OK;
}
}  // namespace darsena_hardware

PLUGINLIB_EXPORT_CLASS(darsena_hardware::SistemaDarsena, hardware_interface::SystemInterface)
