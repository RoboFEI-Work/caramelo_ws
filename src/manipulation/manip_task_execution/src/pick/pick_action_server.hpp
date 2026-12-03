// Servidor da action /pick_tag (no pick_action_server). Declaracao da classe;
// as definicoes ficam nos pick_*.cpp por assunto (2026-12-02, limpeza).
#pragma once

// mtc_pick_action_node: servidor da action /pick_tag (my_robot_msgs/PickTag),
// no pick_action_server: pega o bloco da tag pedida (mesa comum ou prateleira,
// escada de inclinacao 0/15/30 com a IK propria custom_ik), confere a pega pelo
// esforco da garra (/dynamic_joint_states) e guarda o bloco num container de
// bordo livre (container_state_store, yaml container_state_file). Alvo visto
// mas fora de alcance => result.unreachable + suggested_base_shift_m
// (reach_shift); quem move a base e o ReachQueue/NudgeBase do manip_bt.
// Apesar do prefixo 'mtc', nao usa MoveIt Task Constructor: move o braco pelo
// MoveGroupInterface. flock em manipulator_lock_file: um no move o braco por
// vez. Sobe pelo manip_bringup/launch/manip_stack.launch.py (use_pick_place).
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>

#include <tf2/exceptions.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.hpp>
#include <tf2_ros/transform_listener.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif

#include "manip_task_execution/arm_settle.hpp"
#include "manip_task_execution/core/action_feedback.hpp"
#include "manip_task_execution/core/arm_motion.hpp"
#include "manip_task_execution/core/gripper_effort.hpp"
#include "manip_task_execution/core/tag_perception.hpp"
#include "manip_task_execution/container_state_store.hpp"
#include "manip_task_execution/custom_ik.hpp"
#include "manip_task_execution/manip_utils.hpp"
#include "manip_task_execution/manipulator_execution_lock.hpp"
#include "manip_task_execution/reach_shift.hpp"
#include "my_robot_msgs/action/pick_tag.hpp"

class PickActionServer : public rclcpp::Node
{
public:
    using PickTag = my_robot_msgs::action::PickTag;
    using GoalHandlePickTag = rclcpp_action::ServerGoalHandle<PickTag>;
    using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

    PickActionServer();

private:
    static std::string getDefaultContainerStatePath();

    rclcpp_action::Server<PickTag>::SharedPtr action_server_;
    double max_pose_error_m_{0.025};

    // Prateleira (2026-08-12). `shelf_table_poses_` e o GATILHO: se o
    // table_pose do goal estiver nesta lista, o ciclo usa a sequencia de
    // shelf em vez da aproximacao cartesiana de mesa comum.
    static constexpr const char * kShelfStartPose = "pegar_obj_sh";
    std::vector<std::string> shelf_table_poses_;
    std::vector<std::string> shelf_fase1_baixa_ws_;   ///< estacoes com a fase 1 baixa
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr recuo_pick_shelf_client_;
    std::string shelf_ik_reference_frame_;
    std::vector<double> table_down_tilt_ladder_deg_;
    // Fila de alcance (2026-08-28) — parametros.
    bool unreachable_bailout_enabled_{true};
    std::vector<double> unreachable_shift_candidates_m_{0.10, 0.15, 0.20, 0.25};
    double unreachable_shift_margin_m_{0.02};
    // Fila de alcance — estado POR GOAL (zerado em handle_goal): a escada
    // custom da mesa viu o alvo e nenhuma inclinacao teve IK.
    bool last_failure_unreachable_{false};
    // Sugestao de deslocamento da base (base_footprint, + = esquerda; 0 =
    // de lado nao resolve), so calculada no caminho de saida cedo.
    double last_suggested_shift_m_{0.0};
    // Alvo do TCP (manip_base_link) que a escada nao alcancou; vira
    // target_x/target_y do result (diagnostico).
    std::optional<Eigen::Vector3d> last_unreachable_target_;
    bool shelf_j4_free_{true};
    double shelf_j3_max_{2.16};   ///< batente real da junta 3 (rad), so' na IK da shelf
    double shelf_free_max_dev_deg_{30.0};
    double shelf_free_j2_max_{1.2};
    double shelf_grasp_tilt_deg_{45.0};
    double shelf_bottom_pre_lift_m_{0.03};
    double shelf_align_max_lateral_m_{0.07};
    double shelf_phase3_j4_delta_deg_{0.0};
    double shelf_phase3_j3_delta_deg_{0.0};
    /// Juntas da pre-pega (acima do bloco) da pegada "bottom" do ciclo atual;
    /// vazio = sem pre-pega (retorno vai direto a fase 1).
    std::optional<std::array<double, 5>> shelf_lift_q_;
    int grasp_retry_attempts_{2};
    bool skip_failed_pick_after_retries_{true};
    std::string container_state_file_;
    std::unique_ptr<manip_task_execution::ContainerStateStore> container_state_store_;
    std::unique_ptr<manip_task_execution::ManipulatorExecutionLock> execution_lock_;
    // 2026-12-02 (limpeza): infraestrutura comum ao pick e ao place (core/).
    std::unique_ptr<manip_task_execution::ArmMotion> motion_;
    std::unique_ptr<manip_task_execution::TagPerception> tags_;
    std::unique_ptr<manip_task_execution::GripperEffort> effort_;
    std::unique_ptr<manip_task_execution::StatusPublishers> status_;

    void publishStage(
        const std::shared_ptr<GoalHandlePickTag> & goal_handle, const std::string & stage);

    bool sleepInterruptibly(std::chrono::milliseconds duration);
    std::atomic_bool cancel_requested_{false};
    // Item 2.5: causa da ultima falha do ciclo (vira fail_reason no result).
    std::string last_pick_failure_reason_;

    class ExecutionGuard
    {
    public:
        explicit ExecutionGuard(PickActionServer & server)
        : server_(server)
        {
        }

        ~ExecutionGuard()
        {
            release();
        }

        // Libera os recursos UMA unica vez por goal: a 2a chamada (destrutor
        // depois de um finish explicito) soltava o flock ja readquirido pelo
        // goal seguinte e apagava o cancel dele (verificacao adversarial
        // 2026-08-10 — a flag do lock e compartilhada entre goals).
        void release()
        {
            if (!released_) {
                released_ = true;
                server_.releaseExecutionResources();
            }
        }

    private:
        PickActionServer & server_;
        bool released_{false};
    };

    bool cancellationRequested() const;

    std::vector<double> tableDownTiltsRad() const;

    void configureArmInterface(const std::shared_ptr<MoveGroupInterface> & arm);

    std::shared_ptr<MoveGroupInterface> createArmInterface();

    void releaseExecutionResources();

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const PickTag::Goal> goal);

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandlePickTag>);

    void handle_accepted(const std::shared_ptr<GoalHandlePickTag> goal_handle);

    bool pointJ1AtLastSeenTag(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & tag_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        bool is_shelf);

    bool lookPosesForTag(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & tag_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle);

    bool sweepForTag(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & tag_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle);

    bool verifyTcpArrival(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & eef_link,
        const geometry_msgs::msg::Point & target_position,
        const std::string & label,
        const std::string & note = "");

    // PRATELEIRA (2026-08-12): o braco sobe "por fora" antes de estender
    // (senao bate), pela IK propria em duas fases de juntas:
    //   fase 1 — j1 da IK de 45 graus, j2/j3/j4 fixos (shelfPhase1), j5 +1.5708;
    //   fase 2 — j1..j4 da IK da PEGADA (shelf_grasp_tilt_deg), j5 +1.5708.
    // O retorno faz o caminho inverso. Fase 1: j3 124 graus (o servo 3 para
    // em ~2,17 rad, 24/11) e j4 -10; nas estacoes de shelf_fase1_baixa_ws
    // (SH_1, 28/11: batia na parte de cima) j2 15 e j4 -25 graus.
    static constexpr double kShelfPhase1Joint2 = 0.0;
    static constexpr double kShelfPhase1Joint3 = 124.0 * M_PI / 180.0;
    static constexpr double kShelfPhase1Joint4 = -10.0 * M_PI / 180.0;
    static constexpr double kShelfLowPhase1Joint2 = 15.0 * M_PI / 180.0;
    static constexpr double kShelfLowPhase1Joint4 = -25.0 * M_PI / 180.0;
    static constexpr double kShelfWristJoint5 = 1.5708;
    // (kTableForwardWristJoint5 removido em 2026-08-28 junto com a pega
    // frontal da mesa; a shelf continua +1.5708.)

    void recuarAntesDoPickShelf(const std::shared_ptr<MoveGroupInterface> & arm);

    std::array<double, 5> shelfPhase1(
        double j1, const std::shared_ptr<GoalHandlePickTag> & goal_handle) const;

    enum class CustomIkOutcome { kOk, kNoTransform, kNoSolution };

    CustomIkOutcome solveCustomIkForTag(
        const std::string & tag_frame,
        double tilt_from_vertical,
        double q5_fixed,
        const char * label,
        const std::string & cycle_name,
        std::array<double, 5> & q_out,
        double * target_yaw_out = nullptr,
        const manip_task_execution::IkOptions & ik_options =
            manip_task_execution::IkOptions{},
        const manip_task_execution::ArmModel & arm_model =
            manip_task_execution::ArmModel{},
        double target_z_offset = 0.0,
        Eigen::Vector3d * target_out = nullptr);

    bool solveShelfIk(
        const std::string & tag_frame,
        const std::string & cycle_name,
        std::array<double, 5> & q_out);

    bool solveShelfIkAt(
        const std::string & tag_frame,
        double tilt_from_vertical,
        const char * label,
        const std::string & cycle_name,
        std::array<double, 5> & q_out,
        double target_z_offset = 0.0,
        bool * used_free_fallback = nullptr);

    /// Pedido do operador 2026-08-28: na PEGA a base do braco (j1) gira
    /// PRIMEIRO ate o azimute da tag e so depois o resto desce; na VOLTA para
    /// pegar_obj com o bloco, o braco recolhe antes e j1 gira por ULTIMO.
    /// Assim o braco estendido nunca varre a mesa girando.
    bool recompute_ik_after_j1_{true};
    int recompute_ik_settle_ms_{300};
    std::string start_gripper_pose_;
    bool gripper_wide_open_{false};  // full_open ativa (so para enxergar as tags)
    double lift_after_grasp_m_{0.05};
    bool point_j1_at_stale_tag_{false};
    double stale_tag_point_max_age_s_{110.0};
    bool align_j1_only_{false};
    bool pre_ik_tcp2_{true};
    double pre_ik_tcp2_z_{0.30};
    std::vector<double> last_grasp_joints_;  ///< juntas no fechamento da garra (31/08)
    std::mutex execute_scope_mutex_;         ///< ver execute()
    double j1_point_max_abs_rad_{75.0 * M_PI / 180.0};
    // Pega de mesa da tentativa atual (para a subida vertical pos-pega).
    std::optional<Eigen::Vector3d> last_table_grasp_target_;
    double last_table_grasp_tilt_{0.0};
    std::array<double, 5> last_table_grasp_q_{};

    bool approachShelfTarget(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & tag_frame,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        std::array<double, 5> & q_ik_out);

    bool retreatFromShelf(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q_ik,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle);

    // -----------------------------------------------------------------------
    // MESA COMUM pela IK custom (2026-08-17) — tentativas 1 e 2 (por cima,
    // j5 pelo yaw da tag, escada de inclinacao 0/15/30). Mesmo contrato da
    // shelf: a tag e lida UMA vez por inclinacao (no lookup da IK), sem
    // releitura nem verifyTcpArrival depois que o braco comeca a se mover —
    // as juntas sao exatas e a protecao contra "pegar o vazio" e a
    // verificacao de esforco da garra.
    // 2026-08-28: a pega frontal (90 graus) foi removida; o desfecho virou
    // enum para a fila de alcance distinguir "alvo visto sem IK"
    // (kUnreachable, a base pode se deslocar) de "tag perdida" e de "falha
    // de execucao" (ambas retentaveis como antes).
    enum class TableApproachResult
    {
        kOk,
        kNoTransform,   ///< TF da tag sumiu durante a aproximacao
        kUnreachable,   ///< TODAS as inclinacoes deram kNoSolution (alvo guardado)
        kMoveFailed,    ///< IK ok, mas o plano/execucao ate as juntas falhou
    };

    TableApproachResult approachTableTargetCustomIk(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & tag_frame,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle);

    bool liftAfterGraspTable(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle);

    void handleTableUnreachable(
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        bool & retryable_failure);

    // createApproachTask/executeTask REMOVIDOS (auditoria 2026-08-07, item
    // 1.3): a task MTC era um CurrentState->MoveTo("pegar_obj") REDUNDANTE
    // (o fluxo ja leva o braco a pegar_obj com recovery logo antes), a falha
    // era sempre engolida pelo fallback, e task.execute() do MTC espera o
    // result SEM timeout — resposta perdida no DDS = server "ocupado" para
    // sempre (raiz dos travamentos e do bug "server ocupado" de 04/08).

    // Auditoria 2026-08-07, item 2.2: o desfecho do transporte distingue
    // falha COM o bloco ainda na garra (nunca pode virar skip "sucesso" — o
    // gripper_open do proximo goal derrubaria o bloco no chassi) de falha
    // DEPOIS de soltar (bloco JA no container = sucesso de fato).
    enum class TransferOutcome { kOk, kFailHolding, kFailAfterRelease };

    TransferOutcome transferGraspedObjectToContainer(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & container_pose,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        bool is_shelf);

    bool runTransferWithRetry(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & container_pose,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        bool is_shelf,
        bool & object_still_grasped);

    bool alignCameraToTagXY(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & tag_frame,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        const std::string & cycle_name);

    // runCameraAlignmentRetry REMOVIDO (auditoria 2026-08-07, item 3.4):
    // era codigo morto — definido e nunca chamado; prometia um retry que
    // nao existia (parametro use_camera_alignment_retry sem efeito).

    bool runPickCycle(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & tag_frame,
        const std::string & container_pose,
        const std::string & cycle_name,
        const std::shared_ptr<GoalHandlePickTag> & goal_handle,
        bool is_shelf,
        bool & retryable_failure,
        bool & object_still_grasped);

    void execute(const std::shared_ptr<GoalHandlePickTag> goal_handle);
};
