// GripperEffort (contrato em core/gripper_effort.hpp): le o esforco dos
// motores da garra em /dynamic_joint_states e decide se ela fechou SOBRE um
// objeto (esforco minimo e aumento em relacao a garra aberta).
#include "manip_task_execution/core/gripper_effort.hpp"

#include <cmath>

namespace manip_task_execution
{

GripperEffort::GripperEffort(rclcpp::Node & node, std::function<bool()> cancelled)
: logger_(node.get_logger()), cancelled_(std::move(cancelled))
{
  enabled_ = node.declare_parameter<bool>("verify_grasp_effort", true);
  min_effort_nm_ = node.declare_parameter<double>("grasp_min_effort_nm", 0.15);
  min_increase_nm_ = node.declare_parameter<double>("grasp_min_effort_increase_nm", 0.05);
  // 2026-11-26: 0,8 -> 0,4 s (garra vazia ~0,01 Nm, com bloco ~0,85: separa com folga).
  sample_duration_s_ = node.declare_parameter<double>("grasp_effort_sample_duration", 0.4);
  max_age_s_ = node.declare_parameter<double>("grasp_effort_max_age", 0.4);
  // SensorDataQoS: telemetria a 100 Hz vinda da Pi; so' interessa a mais nova.
  sub_ = node.create_subscription<control_msgs::msg::DynamicJointState>(
    "/dynamic_joint_states", rclcpp::SensorDataQoS(),
    [this](control_msgs::msg::DynamicJointState::SharedPtr m) {onState(m);});
}

void GripperEffort::onState(const control_msgs::msg::DynamicJointState::SharedPtr msg)
{
  std::optional<double> m6, m7;
  for (std::size_t i = 0; i < msg->joint_names.size() && i < msg->interface_values.size(); ++i) {
    const auto & name = msg->joint_names[i];
    if (name != "manip_joint6" && name != "manip_joint7") {
      continue;
    }
    const auto & iv = msg->interface_values[i];
    for (std::size_t j = 0; j < iv.interface_names.size() && j < iv.values.size(); ++j) {
      if (iv.interface_names[j] == "effort") {
        (name == "manip_joint6" ? m6 : m7) = iv.values[j];
        break;
      }
    }
  }
  if (!m6 || !m7) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  last_.motor6 = *m6;
  last_.motor7 = *m7;
  ++last_.sequence;
  last_time_ = std::chrono::steady_clock::now();
  available_ = true;
}

std::optional<GripperEffort::Sample> GripperEffort::fresh() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!available_ ||
    std::chrono::steady_clock::now() - last_time_ > std::chrono::duration<double>(max_age_s_))
  {
    return std::nullopt;
  }
  return Sample{std::abs(last_.motor6), std::abs(last_.motor7), last_.sequence};
}

std::optional<GripperEffort::Sample> GripperEffort::waitFresh(
  std::chrono::milliseconds timeout) const
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (cancelled()) {
      return std::nullopt;
    }
    if (const auto s = fresh()) {
      return s;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  return std::nullopt;
}

bool GripperEffort::verifyGrasp(const Sample & baseline, const std::string & cycle_name) const
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(sample_duration_s_);
  double sum6 = 0.0, sum7 = 0.0;
  std::size_t n = 0;
  std::uint64_t last_seq = baseline.sequence;
  while (std::chrono::steady_clock::now() < deadline) {
    if (cancelled()) {
      return false;
    }
    const auto s = fresh();
    if (s && s->sequence != last_seq) {
      sum6 += s->motor6;
      sum7 += s->motor7;
      ++n;
      last_seq = s->sequence;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  if (n == 0) {
    RCLCPP_ERROR(
      logger_, "[%s] verificacao da garra falhou: sem amostras de esforco", cycle_name.c_str());
    return false;
  }
  const double avg6 = sum6 / static_cast<double>(n);
  const double avg7 = sum7 / static_cast<double>(n);
  RCLCPP_INFO(
    logger_, "[%s] esforco da garra: M6 base=%.3f media=%.3f; M7 base=%.3f media=%.3f Nm; "
    "amostras=%zu", cycle_name.c_str(), baseline.motor6, avg6, baseline.motor7, avg7, n);
  return avg6 >= min_effort_nm_ && avg6 - baseline.motor6 >= min_increase_nm_ &&
         avg7 >= min_effort_nm_ && avg7 - baseline.motor7 >= min_increase_nm_;
}

}  // namespace manip_task_execution
