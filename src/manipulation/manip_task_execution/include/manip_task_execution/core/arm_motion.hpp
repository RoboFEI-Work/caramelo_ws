// ArmMotion: tudo o que o pick e o place fazem para MOVER o braco pelo MoveIt
// (2026-12-02, limpeza: antes era uma copia em cada no).
//
// - interfaces MoveGroupInterface criadas uma vez e reaproveitadas entre goals
//   (criar a cada goal ja' travou no robo, 17/11);
// - plan/execute com PRAZO no cliente: o MoveGroupInterface bloqueia sem timeout
//   e uma resposta perdida no DDS pendurava o no (auditoria 07/08);
// - depois de cada execucao, espera o grupo PARAR (arm_settle.hpp);
// - movimentos por juntas, inteiros ou em duas etapas (umas juntas antes);
// - braco + garra numa trajetoria so' (grupo arm_with_gripper).
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include "manip_task_execution/arm_settle.hpp"

namespace manip_task_execution
{

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using JointArray = std::array<double, 5>;

class ArmMotion
{
public:
  /// `cancelled` = o goal atual foi cancelado (checado entre as etapas).
  /// Declara os parametros de assentamento (arm_settle) e usar_arm_with_gripper.
  ArmMotion(rclcpp::Node & node, std::function<bool()> cancelled);

  // ---- interfaces ----
  /// Cria a interface do grupo com prazo de 15 s (sonda o move_group antes:
  /// sem ele no ar o construtor do MoveIt aborta o processo). nullptr = falhou.
  std::shared_ptr<MoveGroupInterface> makeInterface(const std::string & group);
  /// A interface ativa do grupo ("arm" ou "gripper"), limpa, ou uma nova.
  std::shared_ptr<MoveGroupInterface> interfaceFor(const std::string & group);
  void setActive(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper);
  /// Para o braco, a garra e o braco+garra (cancelamento).
  void stop();

  // ---- planejar e executar ----
  bool plan(
    const std::shared_ptr<MoveGroupInterface> & iface, MoveGroupInterface::Plan & out,
    const std::string & label);
  bool execute(
    const std::shared_ptr<MoveGroupInterface> & iface, const MoveGroupInterface::Plan & plan,
    const std::string & label);
  bool planAndExecute(const std::shared_ptr<MoveGroupInterface> & iface, const std::string & label);
  /// planAndExecute com fatores de velocidade/aceleracao reduzidos (prateleira);
  /// devolve os fatores a 1.0 no fim.
  bool planAndExecuteScaled(
    const std::shared_ptr<MoveGroupInterface> & iface, const std::string & label,
    double vel_scale, double acc_scale);

  // ---- estado e movimentos por juntas ----
  bool armStateAvailable(const std::shared_ptr<MoveGroupInterface> & arm);
  std::vector<double> currentJoints(const std::shared_ptr<MoveGroupInterface> & arm);
  /// Vai ao alvo de juntas (planejado pelo MoveIt: colisao, prazos). Na falha
  /// loga o erro por junta (qual junta ficou fora).
  bool moveToJoints(
    const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
    const std::string & label);
  /// Duas etapas: primeiro so' as juntas `primeiro` (indices 0..4; as outras
  /// paradas), depois o resto. Uma etapa so' quando a 1a nao mudaria nada.
  bool moveJointsFirst(
    const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
    const std::vector<int> & primeiro, const std::string & label);
  /// Duas etapas: as juntas `por_ultimo` ficam paradas na 1a etapa.
  bool moveJointsLast(
    const std::shared_ptr<MoveGroupInterface> & arm, const JointArray & q,
    const std::vector<int> & por_ultimo, const std::string & label);
  /// j1..j5 de uma pose nomeada do SRDF (false se faltar alguma junta).
  static bool namedPoseJoints(
    const std::shared_ptr<MoveGroupInterface> & arm, const std::string & name, JointArray & q);

  /// Braco + garra numa trajetoria so' ate' a pose nomeada (grupo
  /// arm_with_gripper). false = desligado/indisponivel/falhou: quem chama faz
  /// o caminho em duas partes (garra, depois braco).
  bool moveArmWithGripper(const std::string & pose, const std::string & label);

private:
  bool cancelled() const {return cancelled_ && cancelled_();}
  rclcpp::Logger logger() const {return node_.get_logger();}

  rclcpp::Node & node_;
  std::function<bool()> cancelled_;
  ArmSettleParams settle_params_;
  std::unique_ptr<JointStateCache> joint_cache_;
  std::mutex mutex_;
  std::shared_ptr<MoveGroupInterface> arm_;
  std::shared_ptr<MoveGroupInterface> gripper_;
  std::shared_ptr<MoveGroupInterface> combo_;   ///< arm_with_gripper (criada 1x)
  bool combo_tried_{false};
};

}  // namespace manip_task_execution
