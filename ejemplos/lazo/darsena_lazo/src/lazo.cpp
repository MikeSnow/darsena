// Controlador de 1 kHz para el lazo cerrado con Dársena (hito 6): por cada /joint_states, un /joint_commands
// con el mismo sello (así Dársena empareja ida y vuelta y mide la latencia). Mueve art_1 con una senoide lenta.
//   ros2 run darsena_lazo lazo [segundos=65]
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

using sensor_msgs::msg::JointState;

class Lazo : public rclcpp::Node {
 public:
  Lazo() : Node("darsena_lazo") {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();
    pub_ = create_publisher<JointState>("/joint_commands", qos);
    sub_ = create_subscription<JointState>("/joint_states", qos, [this](const JointState& m) { responder(m); });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { RCLCPP_INFO(get_logger(), "%zu mandos", n_); });
  }

 private:
  void responder(const JointState& m) {
    const double t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    JointState c;
    c.header.stamp = m.header.stamp;  // el mismo sello: así se empareja ida y vuelta
    c.name = {"art_1", "art_2", "art_3", "art_4", "art_5", "art_6"};
    c.position = {0.5 * std::sin(0.5 * t), -0.4, 1.0, 0.0, 0.9, 0.0};
    pub_->publish(c);
    n_++;
  }
  rclcpp::Publisher<JointState>::SharedPtr pub_;
  rclcpp::Subscription<JointState>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  size_t n_ = 0;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const double segundos = argc > 1 ? std::stod(argv[1]) : 65.0;
  auto nodo = std::make_shared<Lazo>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(nodo);
  const auto fin = std::chrono::steady_clock::now() + std::chrono::duration<double>(segundos);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < fin) ex.spin_once(std::chrono::milliseconds(100));
  rclcpp::shutdown();
  return 0;
}
