// Servidor da action /place_tag (no place_action_server). Declaracao da classe;
// as definicoes ficam nos place_*.cpp por assunto (2026-12-02, limpeza).
#pragma once

// mtc_place_action_node: retira do container de bordo o bloco da tag pedida e
// solta no destino: superficie livre da mesa (place_surface.cpp; sem ela, a
// pose fixa da mesa), pilha sobre outra tag ou sobre a tag de referencia
// (place_stack*.cpp), furo da mesa de precisao (place_pp.cpp), container por
// cor (place_container.cpp) ou prateleira (place_target.cpp). Alvo fora de
// alcance => devolve o bloco ao container e responde unreachable +
// suggested_base_shift_m (quem move a base e' o manip_bt). Nao usa o MoveIt
// Task Constructor apesar do 'mtc' no nome. Estado em container_state_file e
// flock em manipulator_lock_file. Sobe pelo manip_stack.launch.py.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <future>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <algorithm>
#include <limits>
#include <array>
#include <map>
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
#include "manip_task_execution/place_precision.hpp"
#include "manip_task_execution/reach_shift.hpp"
#include "manip_task_execution/surface_place_planner.hpp"
#include "my_robot_msgs/action/place_tag.hpp"

class PlaceActionServer : public rclcpp::Node
{
public:

    using PlaceTag =
        my_robot_msgs::action::PlaceTag;

    using GoalHandlePlaceTag =
        rclcpp_action::ServerGoalHandle<PlaceTag>;

    using MoveGroupInterface =
        moveit::planning_interface::MoveGroupInterface;

    PlaceActionServer();

private:
    static std::string getDefaultContainerStatePath();

    rclcpp_action::Server<PlaceTag>::SharedPtr
        action_server_;
    std::string container_state_file_;
    std::unique_ptr<manip_task_execution::ContainerStateStore> container_state_store_;
    std::vector<std::string> shelf_table_poses_;
    std::string ik_reference_frame_;

    // ---- Multi-place (2026-08-21): parametros relidos a cada goal ----
    bool slot_selection_enabled_{true};
    std::vector<std::string> slot_table_poses_;
    std::vector<std::string> slot_selection_ws_prefixes_;
    std::vector<std::string> slot_obstacle_tag_frames_;
    double slot_observe_dwell_sec_{0.5};
    double slot_observe_max_dz_m_{0.15};
    double slot_observe_min_radial_m_{0.10};
    double slot_min_clearance_m_{0.07};
    double slot_container_clearance_m_{0.13};
    bool slot_memory_enabled_{true};
    double slot_memory_ttl_sec_{600.0};  ///< ver declare_parameter (19/10)
    std::vector<std::string> slot_excluded_poses_;
    double slot_margin_cap_m_{0.20};
    double slot_tie_epsilon_m_{0.01};
    double slot_named_pose_error_m_{0.04};
    double slot_overlap_refuse_margin_m_{-1.0};

    /// Pose nomeada candidata (MesaX / MesaX.N) com a FK do TCP.
    struct TableSlotCandidate
    {
        std::string name;
        std::array<double, 5> q{};
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        bool is_center{false};
        double margin{0.0};
    };

    /// Obstaculo na mesa (tag vista agora ou slot usado antes), no frame da
    /// base do braco.
    struct TableObstacle
    {
        std::string frame;
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        double clearance{0.07};
        std::string origin;   ///< "tf" | "memoria"
        double age_sec{0.0};
        rclcpp::Time stamp;
    };

    /// Onde o bloco foi (ou vai ser) solto — alimenta a memoria de slots.
    struct SlotDecision
    {
        std::string slot;          ///< "superficie", "stack:<base>", "pp:<slot>" ou o frame do container
        std::string table_pose;    ///< nome-base da mesa
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        double margin{0.0};
        /// 2026-10-21: posicao do CUBO (tag, face de cima) vista pela camera
        /// apos soltar, ou o topo esperado - vale sobre a FK do TCP na
        /// memoria (pilha: z do topo para o proximo nivel).
        std::optional<Eigen::Vector3d> cube_p;
    };

    // Estado por goal (zerado em execute()).
    std::optional<rclcpp::Time> pegar_obj_arrival_time_;
    std::optional<SlotDecision> last_slot_decision_;

    // Empilhamento (2026-08-24), ver placeStackedOnFrame.
    double stack_place_z_offset_{0.05};
    double stack_place_x_offset_m_{0.0};
    double stack_place_y_offset_m_{0.0};
    double stack_pre_lift_m_{0.05};
    bool stack_fallback_to_table_{true};
    double stack_arrival_tolerance_m_{0.03};
    std::vector<double> stack_tilt_ladder_deg_;
    int stack_tag_samples_{5};
    int stack_tag_dwell_ms_{700};
    double stack_tag_max_spread_m_{0.02};
    int stack_settle_ms_{300};
    // Base da pilha lida de garra vazia antes do container (2026-11-03).
    bool stack_observe_before_pick_{true};
    bool stack_pre_observe_tcp2_{true};
    struct PreseenStackBase
    {
        std::string frame;
        geometry_msgs::msg::TransformStamped tf;  ///< em ik_reference_frame_
    };
    std::optional<PreseenStackBase> stack_preseen_base_;
    /// Juntas da pre-pose acima da pilha do ciclo atual (subida apos soltar).
    std::optional<std::array<double, 5>> stack_lift_q_;

    // ---- Pilha sobre a tag de referencia (2026-10-21), ver
    // verifyAndCorrectStackedCube. Defaults = os do declare_parameter.
    std::vector<int64_t> stack_reference_tag_ids_;
    // ---- Mesa de precisao refeita (2026-11-16), ver placeOnPpSlot.
    std::vector<int64_t> pp_slot_tag_ids_;
    double pp_tag_ate_o_furo_m_{0.046};
    std::vector<double> pp_recuo_m_{0.060, 0.025, 0.0};
    std::vector<double> pp_altura_m_{0.060, 0.040, 0.020};
    double pp_tolerancia_m_{0.001};
    int pp_correcoes_max_{2};
    double pp_entra_no_furo_m_{0.005};
    double pp_alinhar_base_m_{0.08};
    std::mutex execute_scope_mutex_;   ///< ver execute()
    /// Bloco visto DENTRO do slot na olhada de garra vazia (frame do slot): nao solta ali.
    std::string pp_slot_ocupado_;
    /// Soltou num slot da PP neste ciclo: o que o ajuste depois de soltar precisa.
    struct PpAjuste
    {
        std::string slot_frame;
        std::array<double, 5> q_olhar{};  ///< 1a parada alcancada: a camera ve o furo inteiro
        double z_soltura{0.0};            ///< z do TCP comandado na soltura
        Eigen::Vector3d tag_p{0.0, 0.0, 0.0};  ///< tag do slot lida antes de soltar
        Eigen::Vector3d fora{1.0, 0.0, 0.0};   ///< robo -> tag do slot, no tampo
    };
    std::optional<PpAjuste> pp_ajuste_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pp_medir_client_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pp_slot_pub_;
    double ref_drop_clearance_m_{0.005};
    bool stack_verify_after_release_{true};
    double stack_verify_xy_tolerance_m_{0.012};
    double stack_verify_z_tolerance_m_{0.012};
    bool stack_align_yaw_{true};
    bool stack_memory_fallback_{true};
    int stack_max_level_{4};
    int precision_verify_timeout_ms_{2500};
    /// Verificacao pendente apos soltar na pilha/referencia (runPlaceCycle).
    struct PostReleaseCheck
    {
        std::string base_frame;
        manip_task_execution::StackTargetKind kind{manip_task_execution::StackTargetKind::kCube};
        Eigen::Vector3d expected_top{0.0, 0.0, 0.0};  ///< onde a tag do cubo solto deve ficar
        double yaw{0.0};                               ///< yaw da base (linha dos dedos)
        Eigen::Vector3d tcp_target{0.0, 0.0, 0.0};    ///< TCP mandado na soltura
        double fk_err_xy_m{-1.0};                      ///< erro XY por FK na soltura
    };
    std::optional<PostReleaseCheck> post_release_check_;

    // Container por cor na mesa (2026-08-25), ver placeIntoContainer.
    std::string container_frame_red_;
    std::string container_frame_blue_;
    double container_rim_height_m_{0.07};
    double container_drop_clearance_m_{0.03};
    double cube_height_m_{0.042};
    double container_detect_timeout_sec_{3.0};
    double container_arrival_tolerance_m_{0.03};   // erro em XY (o que decide se cai dentro)
    double container_arrival_z_tolerance_m_{0.06}; // erro em Z: o braco estendido afunda ~2,5 cm (medido 25/08)
    std::vector<double> container_tilt_ladder_deg_;
    bool container_fallback_to_table_{true};
    std::string container_plane_topic_;
    bool container_search_lateral_{true};
    bool container_observe_before_pick_{true};
    /// Container visto de garra vazia (preObserve) — reusado sem reler com o bloco.
    std::optional<PreseenStackBase> container_preseen_;
    double container_search_timeout_sec_{1.5};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr container_plane_z_pub_;
    /// Cota da borda publicada para o goal atual (autoridade do Z do drop).
    std::optional<double> container_plane_z_;
    /// O braco saiu de pegar_obj durante placeIntoContainer (fallback recolhe).
    bool container_arm_moved_{false};
    bool container_exit_pending_{false};   // soltou no container: fechar garra, subir j2/j3, depois o resto
    bool container_close_gripper_on_exit_{true};
    // Varios blocos no mesmo container: candidatos de deslocamento do ponto
    // de soltura no eixo LONGO/curto do container (m). O escolhido e' o mais
    // longe dos blocos ja soltos la (memoria de slots).
    std::vector<double> container_slot_offsets_long_m_{0.022, -0.022, 0.0};
    std::vector<double> container_slot_offsets_short_m_{0.0, 0.0, 0.0};
    double container_exit_gripper_position_{0.170};  // manip_joint6/7: fechada 0.170, aberta -0.2265

    // ---- Fila de alcance (2026-08-28) ----
    bool unreachable_bailout_enabled_{true};
    std::vector<double> unreachable_shift_candidates_m_{0.10, 0.15, 0.20, 0.25};
    double unreachable_shift_margin_m_{0.02};
    // Estado POR GOAL (zerado em execute()): o container/pilha foi VISTO e
    // nenhum candidato x inclinacao teve IK antes de qualquer movimento.
    bool last_failure_unreachable_{false};
    // Sugestao de deslocamento da base (base_footprint, + = esquerda; 0 =
    // de lado nao resolve), so calculada no caminho de saida cedo.
    double last_suggested_shift_m_{0.0};
    // Alvos 3D (manip_base_link) que a escada nao alcancou, na ordem de
    // preferencia (container: candidatos de slot; pilha: 1 alvo). O 1o vira
    // target_x/target_y do result e decide a direcao da busca.
    std::vector<Eigen::Vector3d> last_unreachable_targets_;
    /// O braco saiu de pegar_obj durante placeStackedOnFrame (pre-alinhamento
    /// lateral) — a devolucao do cubo passa por pegar_obj antes.
    bool stack_arm_moved_{false};

    // ---- Superficie livre (2026-10-19), ver placeWithSurfacePlanner ----
    bool surface_place_enabled_{true};
    std::vector<std::string> surface_observe_poses_;
    bool surface_observe_lazy_{true};
    int surface_observe_settle_ms_{300};
    double surface_observe_timeout_sec_{5.0};
    int surface_min_frames_{2};
    std::string surface_grid_topic_;
    std::string surface_observe_topic_;
    std::string surface_table_plane_topic_;
    double surface_cube_size_m_{0.041};
    double surface_footprint_radius_m_{0.029};
    double surface_edge_clearance_m_{0.02};
    double surface_object_clearance_m_{0.02};
    double surface_wall_clearance_m_{0.10};
    double surface_zone_depth_m_{0.20};
    double surface_safety_margin_m_{0.005};
    bool surface_front_fallback_enabled_{true};
    double surface_front_fallback_y_m_{0.163};
    std::string surface_wall_sides_default_;
    bool surface_front_lidar_enabled_{true};
    double surface_front_lidar_half_width_m_{0.25};
    double surface_front_lidar_max_dev_m_{0.12};
    double surface_front_prior_tolerance_m_{0.06};
    std::string surface_scan_topic_;
    std::vector<double> surface_tilt_ladder_deg_{15.0, 30.0};
    double surface_pre_lift_m_{0.05};
    double surface_drop_clearance_m_{0.0};
    double surface_arrival_xy_tolerance_m_{0.02};
    double surface_arrival_z_tolerance_m_{0.06};
    int surface_max_ik_candidates_{12};
    double surface_candidate_spacing_m_{0.02};
    double surface_max_reach_radius_m_{0.45};
    double surface_weight_obstacle_{1.0};
    double surface_weight_edge_{0.5};
    double surface_weight_preferred_{0.6};
    double surface_clearance_cap_m_{0.06};
    double surface_desired_object_clearance_m_{0.06};
    double surface_weight_below_desired_{5.0};
    std::string surface_front_prior_mode_{"camera_first"};
    std::string surface_grid_color_topic_;
    bool surface_replan_color_enabled_{true};
    int surface_island_max_cells_{150};
    /// Motivo estruturado da ultima passagem pela superficie (vai para
    /// result.message): "sem_espaco: validas 0 (rejeitadas: ...)", etc.
    std::string last_surface_summary_;
    /// O braco saiu de pegar_obj para observar (tag_direita/esquerda).
    bool surface_arm_moved_{false};
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr surface_grid_subscription_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr surface_grid_color_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr surface_observe_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr table_plane_z_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr table_height_sub_;
    /// Tampo acima do chao medido no docking (NaN = sem medida deste docking).
    std::atomic<double> measured_table_h_{std::numeric_limits<double>::quiet_NaN()};
    std::mutex surface_mutex_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_surface_grid_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_surface_grid_color_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
    std::uint64_t surface_grid_count_{0};
    /// Deslocamento lateral acumulado da base (m, + = esquerda), do
    /// /manip/base_shift_total (dock_align_node). 0 sem publicacao.
    std::atomic<double> base_shift_total_{0.0};
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr base_shift_total_subscription_;

    double container_place_z_offset_;
    std::unique_ptr<manip_task_execution::ManipulatorExecutionLock> execution_lock_;
    // 2026-12-02 (limpeza): infraestrutura comum ao pick e ao place (core/).
    std::unique_ptr<manip_task_execution::ArmMotion> motion_;
    std::unique_ptr<manip_task_execution::TagPerception> tags_;
    std::unique_ptr<manip_task_execution::GripperEffort> effort_;
    std::unique_ptr<manip_task_execution::StatusPublishers> status_;

    void publishStage(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle, const std::string & stage);

    bool sleepInterruptibly(std::chrono::milliseconds duration);
    bool skip_missing_place_tag_{true};
    bool stack_pre_ik_tcp2_{true};
    double stack_pre_ik_tcp2_z_{0.30};
    // Item 2.5: causa da ultima falha (vira fail_reason no result).
    std::string last_place_failure_reason_;
    std::atomic_bool cancel_requested_{false};

    class ExecutionGuard
    {
    public:
        explicit ExecutionGuard(PlaceActionServer & server)
        : server_(server)
        {
        }

        ~ExecutionGuard()
        {
            release();
        }

        // Libera os recursos UMA unica vez por goal (verificacao adversarial
        // 2026-08-10): a 2a chamada soltava o flock ja readquirido pelo goal
        // seguinte (a flag do lock e compartilhada entre goals e entre os
        // nos pick/place).
        void release()
        {
            if (!released_) {
                released_ = true;
                server_.releaseExecutionResources();
            }
        }

    private:
        PlaceActionServer & server_;
        bool released_{false};
    };

    bool cancellationRequested() const;

    void releaseExecutionResources();

    static bool isContainerTarget(const std::string & target);

    static bool isTagTarget(const std::string & target);

    static bool isTfPlaceTarget(const std::string & target);

    bool isShelfPlaceTarget(const std::string & target) const;

    bool goToShelfWaypoint(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & label);

    bool planAndExecuteShelfSlow(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & label);

    static constexpr const char * kShelfWaypointPose = "pirocao";

    /// Carimbo no futuro alem disto = relogio da camera fora de sincronia: leitura recusada.

    bool approachPlaceTargetCustomIk(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const geometry_msgs::msg::TransformStamped & target_tf,
        const std::string & label);

    // Mesa comum (place_table_memory.cpp): obstaculos vistos agora (TF das
    // tags conhecidas) + memoria dos lugares que o robo ja usou na estacao.
    // Ordem na mesa comum: superficie livre (place_surface.cpp) -> escolha
    // de slot MesaX / MesaX.N por camera (place_table_slots.cpp).

    void reloadSlotParameters();


    bool slotSelectionApplies(
        const std::string & table_pose,
        const std::string & ws_raw,
        std::string * why) const;


    double containerZExtraForTable(const std::string & table_pose);

    double surfaceTargetZ(double tabletop_pose, const std::string & table_pose, double * tampo_out);

    double surfaceZExtraForTable(const std::string & table_pose);

    double zExtraForTable(
        const std::string & table_pose, const std::string & mesas_param,
        const std::string & extras_param, const char * log_tag);

    std::vector<Eigen::Vector2d> containerSlotCandidates(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & frame,
        double frame_yaw,
        const Eigen::Vector3d & target,
        double * extra_z_out = nullptr);

    double clearanceForFrame(const std::string & frame) const;

    bool observeTableObstacles(
        const std::string & carried_tag,
        const Eigen::Vector3d & center_p,
        const std::optional<rclcpp::Time> & not_before,
        std::map<std::string, TableObstacle> & out);

    void addMemoryObstacles(
        const std::string & ws,
        const std::string & carried_tag,
        std::map<std::string, TableObstacle> & out) const;

    double tcpErrorByFk(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const Eigen::Vector3d & target,
        Eigen::Vector3d * actual = nullptr) const;

    void recordSlotUsed(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & ws,
        const std::string & carried_tag);

    // place_table_slots.cpp
    std::vector<TableSlotCandidate> enumerateTableSlots(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base,
        std::string * error) const;
    double marginAt(
        const Eigen::Vector3d & p,
        const std::map<std::string, TableObstacle> & obstacles) const;
    int bestCandidate(const std::vector<TableSlotCandidate> & c, int skip = -1) const;
    static std::string sideOf(const Eigen::Vector3d & p);
    bool goToNamedSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const TableSlotCandidate & slot,
        const std::map<std::string, TableObstacle> & obstacles,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);
    bool placeWithSlotSelection(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        const std::string & ws,
        const std::string & carried_tag,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);
    bool tryPlaceAtSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const TableSlotCandidate & slot,
        const std::map<std::string, TableObstacle> & obstacles,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    // =====================================================================
    // SUPERFICIE LIVRE (2026-10-19): soltar num ponto (x, y) livre do tampo,
    // escolhido pela camera + regras do rulebook 4.4 (ver
    // surface_place_planner.hpp e workstation_surface_node.py).
    //
    // Fluxo (braco em pegar_obj com o bloco):
    //   1. publica a cota do tampo (/manip/table_plane_z) e liga a observacao
    //      (/manip/surface_observe = true zera a grade do no de superficie);
    //   2. para cada pose de observacao: para, espera frames novos, le as
    //      tags/containers por TF e a memoria de slots (viram circulos de
    //      obstaculo), pega a grade fundida e roda o planejador; com
    //      surface_observe_lazy para na 1a vista com plano completo;
    //   3. IK propria nos melhores candidatos (escada 0/15/30 graus, alvo e
    //      elevacao); nenhum resolve => kUnreachable (fila de alcance);
    //   4. volta a pegar_obj se saiu de la, sobe para a elevacao (j1/j4/j5
    //      primeiro, j2/j3 por ultimo), desce na vertical, confere a chegada
    //      por FK; soltar/subir/recolher ficam com runPlaceCycle
    //      (stack_lift_q_ = elevacao).
    // Toda saida sem entrega que nao e' falha de movimento deixa o braco em
    // pegar_obj (ou surface_arm_moved_ ligado para quem chama recolher).
    // =====================================================================
    enum class SurfaceOutcome
    {
        kOk, kNotAvailable, kTableNotSeen, kNoSpace, kUnreachable, kMoveFailed, kArrivalFailed
    };

    static std::string surfaceFailReason(SurfaceOutcome out);

    void reloadSurfaceParameters();

    void publishSurfaceObserve(bool on);

    void publishTablePlaneZ(double tabletop_z);

    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latestSurfaceGrid(std::uint64_t * count = nullptr);

    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latestSurfaceGridColor();

    bool waitForSurfaceFrames(
        const rclcpp::Time & not_before, std::uint64_t count_at_start, int min_frames,
        double timeout_sec);

    static manip_task_execution::SurfaceGrid toSurfaceGrid(const nav_msgs::msg::OccupancyGrid & msg);

    double surfaceObstacleRadius(const TableObstacle & ob) const;

    std::vector<std::pair<double, double>> lidarPointsInArmFrame();

    std::optional<double> frontFromLidar(
        const std::vector<std::pair<double, double>> & pts, double prior_y);

    struct SurfaceChoice
    {
        manip_task_execution::SurfaceCandidate cand;
        std::array<double, 5> q{};
        std::array<double, 5> q_lift{};
        double tilt{0.0};
        Eigen::Vector3d target{0.0, 0.0, 0.0};
    };

    SurfaceOutcome placeWithSurfacePlanner(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        const std::string & ws,
        const std::string & carried_tag,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    // =====================================================================
    // EMPILHAR (2026-08-24): soltar o objeto carregado em cima do objeto da
    // tag `base_frame`, ja apoiado na mesa da estacao.
    //
    // Convencao que fecha a conta (dados reais, ver memoria): o pick leva o
    // TCP ao plano da tag (face de cima do cubo) e o place solta com o TCP na
    // cota em que a tag de um cubo apoiado ficaria. Logo a cota da pilha e'
    // simplesmente "onde a tag do cubo de cima vai ficar":
    //   TCP = (x_base, y_base, z_base + stack_place_z_offset), ferramenta para
    //   baixo, dedos no yaw da tag base. Pre-pose stack_pre_lift_m acima,
    //   descida vertical (mesma inclinacao nas duas), subida apos soltar.
    // =====================================================================
    // kUnreachable (2026-08-28, fila de alcance): alvo VISTO e nenhum
    // candidato x inclinacao teve IK ANTES de qualquer movimento em direcao
    // ao alvo (os alvos ficam em last_unreachable_targets_). Falha de
    // CHEGADA (FK fora da tolerancia) continua kNoIk.
    enum class StackOutcome { kOk, kBaseNotSeen, kNoIk, kMoveFailed, kUnreachable };


    bool stackReadBase(
        const std::string & base_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::optional<rclcpp::Time> & not_before,
        const std::string & cycle_name,
        const std::chrono::milliseconds timeout = std::chrono::milliseconds(5000));

    StackOutcome placeStackedOnFrame(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base_frame,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const manip_task_execution::StackTargetKind kind =
            manip_task_execution::StackTargetKind::kCube,
        const std::string & ws = "");

    bool preObserveStackBase(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base_frame,
        const manip_task_execution::StackTargetKind kind,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const bool pp_slot = false);

    // =====================================================================
    // PILHA (2026-10-21, formato 2026 da competicao).
    //
    // Dois alvos possiveis em goal.stack_on, reconhecidos pelo id da tag
    // (place_precision.hpp; parametro stack_reference_tag_ids):
    //   kReference tag 200 colada no tampo da zona de empilhamento: 1o cubo
    //              da pilha - placeStackedOnFrame com z = tag + folga + cubo;
    //   kCube      tag de um cubo ja na mesa - placeStackedOnFrame de sempre
    //              (+ memoria quando a base nao e' vista, + verificacao).
    // A profundidade da RealSense nao serve a < 0,4 m: tudo e' TAG + FK.
    // =====================================================================

    double stackTcpZOffset(manip_task_execution::StackTargetKind kind) const;

    bool isReferenceKind(manip_task_execution::StackTargetKind kind) const;

    // MESA DE PRECISAO (2026-11-16): o pp_furo_node mede, na imagem, o
    // centro do furo (pela tag do slot) e o pe' do cubo; aqui so' se move o
    // braco, aproximando em poucas paradas e recalculando o alvo (TCP
    // COMANDADO + erro medido; o braco cede com o cubo). Com o cubo sobre o
    // furo a camera nao ve o furo: a ultima conferencia usa a tag do slot +
    // o vetor tag->furo medido antes. Punho com yaw(dedos) = yaw(tag).

    bool isPpSlot(const std::string & frame) const;



    struct PpMedida
    {
        bool ok{false};
        bool furo_visto{false};   ///< furo inteiro na imagem (senao: pela tag + vetor guardado)
        double lat{0.0};          ///< m, + = j1 crescendo
        double rad{0.0};          ///< m, + = para longe da base
        double giro{0.0};         ///< rad, quanto a garra tem de girar
        double alt{0.0};          ///< m, fundo do cubo acima do tampo
        std::string texto;
    };


    PpMedida ppMedir(const std::string & slot_frame);

    StackOutcome placeOnPpSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & slot_frame,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    bool ppMoverDedos(
        const std::shared_ptr<MoveGroupInterface> & gripper, double j6, double j7,
        const std::string & label);

    void ppAjustarCubo(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & cube_frame,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    std::optional<double> currentFingerYaw(
        const std::shared_ptr<MoveGroupInterface> & arm) const;

    double wristForCubeYaw(
        double tag_yaw, double q1, double tilt,
        const std::optional<double> & finger_yaw_now) const;

    std::chrono::milliseconds verifyTimeout() const;

    bool searchTagLateral(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        bool & moved,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage_prefix);

    std::vector<manip_task_execution::StackMemoryEntry> stackMemoryEntries(
        const std::string & ws) const;

    int stackLevelForFrame(const std::string & ws, const std::string & base_frame) const;

    bool stackBaseFromMemory(
        const std::string & ws,
        const std::string & base_frame,
        geometry_msgs::msg::TransformStamped & out_tf) const;

    static bool solveLadderWithLift(
        const Eigen::Vector3d & target,
        double pre_lift,
        const std::vector<double> & ladder_deg,
        std::array<double, 5> & q_final,
        std::array<double, 5> & q_lift,
        double & tilt_out);

    /// O que a camera viu do cubo depois de soltar.
    struct CubeObservation
    {
        bool seen{false};
        Eigen::Vector3d p{0.0, 0.0, 0.0};   ///< tag do cubo (face de cima), manip_base_link
        double yaw{0.0};
    };

    CubeObservation observePlacedCube(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & cube_frame,
        const Eigen::Vector3d & expected_top,
        double yaw_hint,
        const std::vector<double> & ladder_deg,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage,
        double extra_z = 0.0);

    void verifyStackedCube(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & cube_frame,
        const std::string & ws,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    std::string containerFrameForColor(const std::string & color) const;

    static std::string containerColorPt(const std::string & color);

    bool tabletopZForPose(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        double * z_out) const;

    void publishContainerPlaneZ(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<const PlaceTag::Goal> & goal);

    StackOutcome placeIntoContainer(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & color,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        bool dry_run = false);

    bool tryUnreachableBailout(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::vector<double> & tilt_ladder_deg,
        const std::string & log_tag);

    bool moveToPlaceTarget(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & /*gripper*/,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID&,
        std::shared_ptr<const PlaceTag::Goal> goal);

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandlePlaceTag>);

    void handle_accepted(
        const std::shared_ptr<GoalHandlePlaceTag> goal_handle);

    void execute(
        const std::shared_ptr<GoalHandlePlaceTag> goal_handle);

    bool returnCubeToOnboardContainer(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & container_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle);

    bool runPlaceCycle(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string& container_pose,
        const std::string& table_pose,
        const std::shared_ptr<GoalHandlePlaceTag>& goal_handle);
};
