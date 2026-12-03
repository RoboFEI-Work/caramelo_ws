// GripperEffort: confere pelo esforco dos motores da garra (manip_joint6/7, em
// /dynamic_joint_states) se ela esta segurando o bloco (2026-12-02, limpeza:
// antes era uma copia no pick e outra no place).
//
// Parametros (declarados aqui): verify_grasp_effort, grasp_min_effort_nm,
// grasp_min_effort_increase_nm, grasp_effort_sample_duration, grasp_effort_max_age.
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace manip_task_execution
{

class GripperEffort
{
public:
  struct Sample
  {
    double motor6{0.0};
    double motor7{0.0};
    std::uint64_t sequence{0};
  };

  GripperEffort(rclcpp::Node & node, std::function<bool()> cancelled);

  /// verify_grasp_effort: false = a verificacao por esforco esta desligada.
  bool enabled() const {return enabled_;}
  /// Amostra mais nova, se tiver ate' grasp_effort_max_age segundos.
  std::optional<Sample> fresh() const;
  std::optional<Sample> waitFresh(std::chrono::milliseconds timeout) const;
  /// Media das amostras novas durante grasp_effort_sample_duration: os DOIS
  /// motores acima do minimo e com aumento minimo sobre `baseline`.
  bool verifyGrasp(const Sample & baseline, const std::string & cycle_name) const;

private:
  void onState(const control_msgs::msg::DynamicJointState::SharedPtr msg);
  bool cancelled() const {return cancelled_ && cancelled_();}

  rclcpp::Logger logger_;
  std::function<bool()> cancelled_;
  bool enabled_{true};
  double min_effort_nm_{0.15};
  double min_increase_nm_{0.05};
  double sample_duration_s_{0.8};
  double max_age_s_{0.4};
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr sub_;
  mutable std::mutex mutex_;
  Sample last_{};
  std::chrono::steady_clock::time_point last_time_{};
  bool available_{false};
};

}  // namespace manip_task_execution
