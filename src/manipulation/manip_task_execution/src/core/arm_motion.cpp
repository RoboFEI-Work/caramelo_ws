// ArmMotion (contrato em core/arm_motion.hpp): cria os MoveGroupInterface,
// planeja e executa com prazo (e espera o braco assentar), move por juntas em
// duas etapas (algumas juntas primeiro ou por ultimo) e leva braco + garra
// juntos ate uma pose nomeada. Usado pelo pick e pelo place.
#include "manip_task_execution/core/arm_motion.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <thread>

#include <moveit_msgs/action/move_group.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace manip_task_execution
{

namespace
{
/// Roda `fn` numa thread e espera ate' `timeout_s`. No estouro devolve false;
/// a thread orfa fica no busy-wait do MoveIt (custo desprezivel) e escreve
/// so' no que o lambda capturou (sem use-after-free).
template<typename Fn>
bool runWithDeadline(Fn && fn, double timeout_s, const std::string & label, rclcpp::Logger log)
{
  auto prom = std::make_shared<std::promise<bool>>();
  auto fut = prom->get_future();
  std::thread(
    [prom, fn = std::forward<Fn>(fn)]() mutable {
      bool ok = false;
      try {
        ok = fn();
      } catch (...) {
      }
      try {
        prom->set_value(ok);
      } catch (...) {
      }
    }).detach();
  if (fut.wait_for(std::chrono::duration<double>(timeout_s)) == std::future_status::ready) {
    return fut.get();
  }
  RCLCPP_FATAL_STREAM(
    log,
    "DEADLINE de " << timeout_s << "s estourado em '" << label
                   << "'. Olhe o log do move_group: 'Controller is taking too long' = o braco "
                   "pode ter chegado e o controlador da Pi nao declarou sucesso; silencio = "
                   "chamada pendurada (perda DDS), estouros repetidos pedem reiniciar o no.");
  return false;
}

double plannedDurationSec(const MoveGroupInterface::Plan & plan)
{
  const auto & pts = plan.trajectory.joint_trajectory.points;
  return pts.empty() ? 0.0 : rclcpp::Duration(pts.back().time_from_start).seconds();
}

std::string jointList(const std::vector<int> & idx)
{
  std::string s;
  for (const int i : idx) {
    s += (s.empty() ? "j" : "/j") + std::to_string(i + 1);
  }
  return s;
}
}  // namespace

ArmMotion::ArmMotion(rclcpp::Node & node, std::function<bool()> cancelled)
: node_(node), cancelled_(std::move(cancelled))
{
  settle_params_ = declareArmSettleParams(node_);
  joint_cache_ = std::make_unique<JointStateCache>(node_);
  // 2026-11-26 (operador): garra abrindo NO CAMINHO (grupo arm_with_gripper).
  if (!node_.has_parameter("usar_arm_with_gripper")) {
    node_.declare_parameter<bool>("usar_arm_with_gripper", true);
  }
}

std::shared_ptr<MoveGroupInterface> ArmMotion::makeInterface(const std::string & group)
{
  auto probe = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(
    node_.shared_from_this(), "move_action");
  if (!probe->wait_for_action_server(std::chrono::seconds(15))) {
    RCLCPP_ERROR_STREAM(
      logger(), "move_group ('/move_action') indisponivel em 15s — nao construindo "
      "MoveGroupInterface('" << group << "').");
    return nullptr;
  }
  try {
    return std::make_shared<MoveGroupInterface>(
      node_.shared_from_this(), group, std::shared_ptr<tf2_ros::Buffer>(),
      rclcpp::Duration::from_seconds(15.0));
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(
      logger(), "MoveGroupInterface('" << group << "') indisponivel em 15s: " << e.what());
    return nullptr;
  }
}

std::shared_ptr<MoveGroupInterface> ArmMotion::interfaceFor(const std::string & group)
{
  std::shared_ptr<MoveGroupInterface> mgi;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mgi = group == "arm" ? arm_ : gripper_;
  }
  if (!mgi) {
    return makeInterface(group);
  }
  mgi->clearPoseTargets();
  mgi->setStartStateToCurrentState();
  return mgi;
}

void ArmMotion::setActive(
  const std::shared_ptr<MoveGroupInterface> & arm,
  const std::shared_ptr<MoveGroupInterface> & gripper)
{
  std::lock_guard<std::mutex> lock(mutex_);
  arm_ = arm;
  gripper_ = gripper;
}

void ArmMotion::stop()
{
  std::shared_ptr<MoveGroupInterface> arm, gripper, combo;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    arm = arm_;
    gripper = gripper_;
    combo = combo_;
  }
  for (const auto & i : {arm, gripper, combo}) {
    if (i) {
      i->stop();
    }
  }
}

bool ArmMotion::plan(
  const std::shared_ptr<MoveGroupInterface> & iface, MoveGroupInterface::Plan & out,
  const std::string & label)
{
  auto box = std::make_shared<MoveGroupInterface::Plan>();
  const bool ok = runWithDeadline(
    [iface, box]() {return iface->plan(*box) == moveit::core::MoveItErrorCode::SUCCESS;},
    25.0, label + " [plan]", logger());
  if (ok) {
    out = *box;
  } else {
    iface->stop();
  }
  return ok;
}

bool ArmMotion::execute(
  const std::shared_ptr<MoveGroupInterface> & iface, const MoveGroupInterface::Plan & plan,
  const std::string & label)
{
  // Prazo = duracao planejada x3 + 3 s (espelho do monitor do move_group) + 10 s.
  const double timeout_s = plannedDurationSec(plan) * 3.0 + 3.0 + 10.0;
  auto box = std::make_shared<MoveGroupInterface::Plan>(plan);
  const bool ok = runWithDeadline(
    [iface, box]() {return iface->execute(*box) == moveit::core::MoveItErrorCode::SUCCESS;},
    timeout_s, label + " [execute]", logger());
  if (!ok) {
    iface->stop();
  } else {
    // 2026-10-27: o controlador da Pi devolve SUCCEEDED com os servos ainda
    // convergindo; planejar logo rende "start point deviates". Espera parar.
    settleAfterMove(
      *iface, settle_params_, logger(), label, [this]() {return cancelled();},
      joint_cache_.get());
  }
  return ok;
}

bool ArmMotion::planAndExecute(
  const std::shared_ptr<MoveGroupInterface> & iface, const std::string & label)
{
  if (cancelled()) {
    return false;
  }
  MoveGroupInterface::Plan p;
  if (!plan(iface, p, label)) {
    RCLCPP_ERROR_STREAM(logger(), "Planning failed: " << label);
    return false;
  }
  if (cancelled()) {
    return false;
  }
  const bool ok = execute(iface, p, label);
  if (cancelled()) {
    return false;
  }
  if (!ok) {
    RCLCPP_ERROR_STREAM(logger(), "Execution failed: " << label);
  }
  return ok;
}

bool ArmMotion::planAndExecuteScaled(
  const std::shared_ptr<MoveGroupInterface> & iface, const std::string & label,
  double vel_scale, double acc_scale)
{
  const double vel = std::clamp(vel_scale, 0.05, 1.0);
  const double acc = std::clamp(acc_scale, 0.05, 1.0);
  RCLCPP_INFO(
    logger(), "%s com velocidade %.2f / aceleracao %.2f.", label.c_str(), vel, acc);
  iface->setMaxVelocityScalingFactor(vel);
  iface->setMaxAccelerationScalingFactor(acc);
  const bool ok = planAndExecute(iface, label);
  iface->setMaxVelocityScalingFactor(1.0);
  iface->setMaxAccelerationScalingFactor(1.0);
  return ok;
}

bool ArmMotion::armStateAvailable(const std::shared_ptr<MoveGroupInterface> & arm)
{
  // Estado pela hora de CHEGADA do joint_states (nao depende do relogio da
  // Pi); amostra velha (> 0,1 s) => metodo do MoveGroupInterface.
  std::vector<double> v;
  if (joint_cache_ && joint_cache_->read(arm->getJointNames(), 0.1, v)) {
    return true;
  }
  return static_cast<bool>(arm->getCurrentState(2.0));
}

std::vector<double> ArmMotion::currentJoints(const std::shared_ptr<MoveGroupInterface> & arm)
{
  std::vector<double> v;
  if (joint_cache_ && joint_cache_->read(arm->getJointNames(), 0.1, v)) {
    return v;
  }
  return arm->getCurrentJointValues();
}

bool ArmMotion::moveToJoints(
  const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
  const std::string & label)
{
  if (cancelled()) {
    return false;
  }
  if (!armStateAvailable(arm)) {
    RCLCPP_ERROR(logger(), "Sem estado atual do braco antes de '%s'.", label.c_str());
    return false;
  }
  arm->setStartStateToCurrentState();
  arm->setEndEffectorLink("tcp");
  arm->setJointValueTarget(std::vector<double>(q.begin(), q.end()));
  if (planAndExecute(arm, label)) {
    return true;
  }
  // 2026-08-13: com GOAL_TOLERANCE_VIOLATED o log nao dizia QUAL junta ficou fora.
  const std::vector<double> atual = arm->getCurrentJointValues();
  for (std::size_t i = 0; i < q.size() && i < atual.size(); ++i) {
    const double erro = atual[i] - q[i];
    RCLCPP_ERROR(
      logger(), "[%s] j%zu alvo=%.4f atual=%.4f erro=%+.4f rad%s", label.c_str(), i + 1, q[i],
      atual[i], erro, std::abs(erro) > 0.10 ? "  <-- FORA da tolerancia 0.10" : "");
  }
  return false;
}

bool ArmMotion::moveJointsFirst(
  const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
  const std::vector<int> & primeiro, const std::string & label)
{
  if (!armStateAvailable(arm)) {
    RCLCPP_WARN(logger(), "[%s] sem estado atual - movimento unico.", label.c_str());
    return moveToJoints(arm, q, label);
  }
  const std::vector<double> cur = currentJoints(arm);
  if (cur.size() < q.size()) {
    RCLCPP_WARN(logger(), "[%s] estado atual incompleto - movimento unico.", label.c_str());
    return moveToJoints(arm, q, label);
  }
  JointArray etapa1{cur[0], cur[1], cur[2], cur[3], cur[4]};
  for (const int i : primeiro) {
    etapa1[i] = q[i];
  }
  bool difere_do_atual = false, difere_do_alvo = false;
  for (std::size_t i = 0; i < q.size(); ++i) {
    difere_do_atual = difere_do_atual || std::abs(etapa1[i] - cur[i]) > 1e-3;
    difere_do_alvo = difere_do_alvo || std::abs(etapa1[i] - q[i]) > 1e-3;
  }
  if (difere_do_atual && difere_do_alvo &&
    !moveToJoints(arm, etapa1, label + " [so " + jointList(primeiro) + "]"))
  {
    return false;
  }
  return moveToJoints(arm, q, label + " [resto]");
}

bool ArmMotion::moveJointsLast(
  const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
  const std::vector<int> & por_ultimo, const std::string & label)
{
  std::vector<int> primeiro;
  for (int i = 0; i < static_cast<int>(q.size()); ++i) {
    if (std::find(por_ultimo.begin(), por_ultimo.end(), i) == por_ultimo.end()) {
      primeiro.push_back(i);
    }
  }
  return moveJointsFirst(arm, q, primeiro, label + " [" + jointList(por_ultimo) + " por ultimo]");
}

bool ArmMotion::namedPoseJoints(
  const std::shared_ptr<MoveGroupInterface> & arm, const std::string & name, JointArray & q)
{
  static const std::array<const char *, 5> kJoints{
    "manip_joint1", "manip_joint2", "manip_joint3", "manip_joint4", "manip_joint5"};
  const std::map<std::string, double> jv = arm->getNamedTargetValues(name);
  for (std::size_t i = 0; i < kJoints.size(); ++i) {
    const auto it = jv.find(kJoints[i]);
    if (it == jv.end()) {
      return false;
    }
    q[i] = it->second;
  }
  return true;
}

bool ArmMotion::moveArmWithGripper(const std::string & pose, const std::string & label)
{
  if (!node_.get_parameter("usar_arm_with_gripper").as_bool()) {
    return false;
  }
  std::shared_ptr<MoveGroupInterface> combo;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    combo = combo_;
  }
  if (!combo && !combo_tried_) {
    combo_tried_ = true;
    combo = makeInterface("arm_with_gripper");
    if (!combo) {
      RCLCPP_WARN(
        logger(), "[BRACO+GARRA] grupo 'arm_with_gripper' indisponivel - garra e braco "
        "em separado.");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    combo_ = combo;
  }
  if (!combo || cancelled()) {
    return false;
  }
  combo->clearPoseTargets();
  combo->setStartStateToCurrentState();
  combo->setMaxVelocityScalingFactor(1.0);
  combo->setMaxAccelerationScalingFactor(1.0);
  if (!combo->setNamedTarget(pose)) {
    RCLCPP_WARN(
      logger(), "[BRACO+GARRA] sem o estado '%s' em arm_with_gripper - garra e braco em separado.",
      pose.c_str());
    return false;
  }
  if (!planAndExecute(combo, label + " [braco+garra]")) {
    RCLCPP_WARN(
      logger(), "[BRACO+GARRA] '%s' falhou - garra e braco em separado.", pose.c_str());
    return false;
  }
  return true;
}

}  // namespace manip_task_execution
