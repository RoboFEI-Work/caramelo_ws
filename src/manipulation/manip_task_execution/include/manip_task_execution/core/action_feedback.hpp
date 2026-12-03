// Pecas pequenas que o pick e o place repetiam (2026-12-02, limpeza):
// stage no feedback da action, rotulo da tarefa (/manip/task_label, telinha),
// "braco ativo" do gate da camera (/manip/pick_active, /manip/place_active) e
// espera interrompivel por cancelamento.
#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace manip_task_execution
{

/// Publica o stage no feedback da action e no log (`tag` = "[ACTION]", "[PLACE]"...).
template<typename ActionT>
void publishStage(
  const rclcpp::Logger & logger, const char * tag,
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
  const std::string & stage)
{
  auto feedback = std::make_shared<typename ActionT::Feedback>();
  feedback->current_stage = stage;
  goal_handle->publish_feedback(feedback);
  RCLCPP_INFO(logger, "%s stage=%s", tag, stage.c_str());
}

/// Dorme `duration` em passos de 50 ms; false = cancelado no meio.
inline bool sleepInterruptibly(
  std::chrono::milliseconds duration, const std::function<bool()> & cancelled)
{
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < deadline) {
    if (cancelled && cancelled()) {
      return false;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }
  return true;
}

/// "tag_25" -> "TAG 25" (rotulo da telinha).
inline std::string tagLabelName(const std::string & tag_frame)
{
  return tag_frame.rfind("tag_", 0) == 0 ? "TAG " + tag_frame.substr(4) : tag_frame;
}

/// Topicos latched de status do no: rotulo da tarefa (vazio = terminou) e
/// "braco ativo" (o gate liga a camera enquanto pick ou place estiver ativo).
class StatusPublishers
{
public:
  StatusPublishers(rclcpp::Node & node, const std::string & active_topic)
  {
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    active_ = node.create_publisher<std_msgs::msg::Bool>(active_topic, latched);
    label_ = node.create_publisher<std_msgs::msg::String>("/manip/task_label", latched);
  }
  void active(bool on)
  {
    std_msgs::msg::Bool m;
    m.data = on;
    active_->publish(m);
  }
  void label(const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text;
    label_->publish(m);
  }

private:
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr label_;
};

}  // namespace manip_task_execution
