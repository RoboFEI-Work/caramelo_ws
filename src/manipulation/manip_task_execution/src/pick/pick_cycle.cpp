// O ciclo do pick: achar a tag, aproximar (mesa ou prateleira), fechar a
// garra, conferir a pega pelo esforco, subir e guardar o objeto no container
// de bordo (com nova tentativa se a transferencia falhar). Tambem alinha a
// camera em XY sobre a tag antes da leitura final.
#include "pick_action_server.hpp"

auto PickActionServer::transferGraspedObjectToContainer(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & container_pose,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    bool is_shelf) -> TransferOutcome
{
    // Prateleira (pedido 2026-08-17): NUNCA passar por pegar_obj com o
    // bloco vindo da estante. Mesa: recolhe j2..j5 e gira a j1 por ultimo (o bloco nao varre a
    // mesa girando), como fazia o retorno a pegar_obj. Prateleira
    // (2026-11-19): de pegar_obj_sh ao pre_container num movimento so',
    // sem a pose intermediaria com a j1 parada.
    publishStage(goal_handle, "going_pre_container");
    std::array<double, 5> q_pre{};
    const bool shelf_direto =
      is_shelf && this->get_parameter("shelf_pre_container_direto").as_bool();
    if (manip_task_execution::ArmMotion::namedPoseJoints(arm, "pre_container", q_pre)) {
        const bool ok = shelf_direto ?
          motion_->moveToJoints(arm, q_pre, cycle_name + " pre_container [shelf, direto]") :
          motion_->moveJointsLast(arm, q_pre, {0}, cycle_name + " pre_container");
        if (!ok) {
            return TransferOutcome::kFailHolding;
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "[%s] pre_container sem juntas nomeadas - movimento unico.", cycle_name.c_str());
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pre_container");
        if (!motion_->planAndExecute(arm, cycle_name + " pre_container")) {
            return TransferOutcome::kFailHolding;
        }
    }

    publishStage(goal_handle, "going_container");
    arm->setStartStateToCurrentState();
    arm->setNamedTarget(container_pose);
    if (!motion_->planAndExecute(arm, cycle_name + " " + container_pose)) {
        return TransferOutcome::kFailHolding;
    }

    publishStage(goal_handle, "opening_gripper");
    gripper->setStartStateToCurrentState();
    gripper->setNamedTarget("gripper_open");
    if (!motion_->planAndExecute(gripper, cycle_name + " open gripper")) {
        return TransferOutcome::kFailHolding;
    }

    publishStage(goal_handle, "going pre_container_final");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pre_container");
    if (!motion_->planAndExecute(arm, cycle_name + " pre_container final")) {
        return TransferOutcome::kFailAfterRelease;
    }
    return TransferOutcome::kOk;
}

bool PickActionServer::runTransferWithRetry(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & container_pose,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    bool is_shelf,
    bool & object_still_grasped)
{
    TransferOutcome transfer = transferGraspedObjectToContainer(
        arm, gripper, container_pose, cycle_name, goal_handle, is_shelf);
    if (transfer == TransferOutcome::kFailHolding) {
        transfer = transferGraspedObjectToContainer(
            arm, gripper, container_pose,
            cycle_name + " transfer_retry", goal_handle, is_shelf);
    }
    if (transfer == TransferOutcome::kFailHolding) {
        // Item 2.2b: NUNCA vira skip — o gripper_open do proximo goal
        // derrubaria o bloco no chassi. Aborta o goal com causa explicita.
        object_still_grasped = true;
        last_pick_failure_reason_ = "object_still_grasped";
        return false;
    }
    if (transfer == TransferOutcome::kFailAfterRelease) {
        // Item 2.2a: bloco JA depositado no container — sucesso de fato
        // (so a saida falhou); contabilizar ocupacao normalmente.
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] saida do container falhou, mas o bloco JA foi solto no "
            "%s — contabilizando como sucesso.",
            cycle_name.c_str(), container_pose.c_str());
    }
    return true;
}

bool PickActionServer::alignCameraToTagXY(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & tag_frame,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    const std::string & cycle_name)
{
    publishStage(goal_handle, "camera_xy_alignment");

    geometry_msgs::msg::TransformStamped tag_tf;
    if (!tags_->waitFresh(
            "manip_base_link",
            tag_frame,
            tag_tf,
            std::chrono::milliseconds(900),
            std::chrono::milliseconds(100),
            cycle_name + " camera_xy_alignment")) {
        return false;
    }

    constexpr double kTagXNearZero = 0.1;
    constexpr double kTagYNearZero = 0.7;
    const double tag_x = tag_tf.transform.translation.x;
    const double tag_y = tag_tf.transform.translation.y;

    if (align_j1_only_) {
        // 2026-08-29 (pedido do operador): so a j1 aponta para a tag; o
        // resto do braco fica onde esta (sem tag_esquerda/direita/cima).
        std::vector<double> joints;
        if (arm->getCurrentState(2.0)) {
            joints = arm->getCurrentJointValues();
        }
        if (joints.size() < 5) {
            RCLCPP_WARN(this->get_logger(), "[%s] alinhamento j1: sem estado atual do braco — falha retentavel.", cycle_name.c_str());
            return false;
        }
        if (tag_y < 0.05) {
            RCLCPP_WARN(this->get_logger(), "[%s] alinhamento j1: tag em y=%.3f (atras/no eixo do braco) — sem giro.", cycle_name.c_str(), tag_y);
            return true;
        }
        double delta = std::atan2(tag_y, tag_x) - joints[0];
        while (delta > M_PI) {delta -= 2.0 * M_PI;}
        while (delta < -M_PI) {delta += 2.0 * M_PI;}
        if (std::abs(delta) < 0.03) {
            return true;
        }
        delta = std::max(-j1_point_max_abs_rad_, std::min(j1_point_max_abs_rad_, delta));
        joints[0] += delta;
        arm->setStartStateToCurrentState();
        if (!arm->setJointValueTarget(joints) || !motion_->planAndExecute(arm, cycle_name + " align j1")) {
            return false;
        }
        RCLCPP_INFO(
            this->get_logger(), "[%s] camera alinhada girando so a j1 (%+.2f rad) para a %s.",
            cycle_name.c_str(), delta, tag_frame.c_str());
        return sleepInterruptibly(std::chrono::milliseconds(120));
    }

    std::string target;
    if (std::abs(tag_x) > kTagXNearZero) {
        if (tag_x > 0.0) {
            target = std::abs(tag_y) > kTagYNearZero ?
                "tag_direita_cima" :
                "tag_direita";
        } else {
            target = std::abs(tag_y) > kTagYNearZero ?
                "tag_esquerda_cima" :
                "tag_esquerda";
        }
    } else if (std::abs(tag_y) > kTagYNearZero) {
        target = "tag_cima";
    }

    if (target.empty()) {
        return true;
    }

    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget(target);
    if (!motion_->planAndExecute(arm, cycle_name + " " + target)) {
        return false;
    }

    return sleepInterruptibly(std::chrono::milliseconds(120));
}

bool PickActionServer::runPickCycle(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & tag_frame,
    const std::string & container_pose,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    bool is_shelf,
    bool & retryable_failure,
    bool & object_still_grasped)
{
    // Auditoria 2026-08-07, item 2.3: TODA falha PRE-grasp e retentavel
    // (as tentativas extras cobrem o caso mais comum dos logs — falha
    // de IK/plan — que antes pulava a tag na 1a). Cada porta de falha
    // NOMEIA a causa no log e no fail_reason. Falha pos-grasp
    // (transfer com bloco na garra) NAO seta o flag.
    retryable_failure = false;
    publishStage(goal_handle, "detecting_tag");
    tags_->waitForCameraStream(cycle_name);

    geometry_msgs::msg::TransformStamped tag_tf;
    if (!tags_->waitFresh(
            "base_footprint",
            tag_frame,
            tag_tf,
            std::chrono::milliseconds(900),
            std::chrono::milliseconds(100),
            cycle_name + " detect_tag")
        && !pointJ1AtLastSeenTag(arm, tag_frame, tag_tf, cycle_name, goal_handle, is_shelf)
        && !(is_shelf ? sweepForTag(arm, tag_frame, tag_tf, cycle_name, goal_handle) :
             lookPosesForTag(arm, tag_frame, tag_tf, cycle_name, goal_handle)))
    {
        retryable_failure = true;
        last_pick_failure_reason_ = "tag_nao_encontrada";
        return false;
    }

    // Pedido do operador 2026-08-15: na PRATELEIRA nao ha pre-aproximacao
    // — o alinhamento XY da camera foi pensado para a vista de cima da
    // mesa; em frente a estante ele so move o braco a toa perto da
    // estrutura. Deteccao e varredura continuam valendo nos dois casos.
    if (!is_shelf) {
        publishStage(goal_handle, "pre_approach");
        if (!alignCameraToTagXY(
                arm,
                tag_frame,
                goal_handle,
                cycle_name + " pre_approach_xy")) {
            retryable_failure = true;
            last_pick_failure_reason_ = "align_camera_falhou";
            return false;
        }
    }

    if (!sleepInterruptibly(std::chrono::milliseconds(120))) {
        return false;  // cancelamento: nao retentar
    }

    if (!tags_->waitFresh(
            "base_footprint",
            tag_frame,
            tag_tf,
            std::chrono::milliseconds(700),
            std::chrono::milliseconds(100),
            cycle_name + " final_approach")) {
        retryable_failure = true;
        last_pick_failure_reason_ = "tag_perdida_na_aproximacao";
        return false;
    }

    arm->setMaxVelocityScalingFactor(1.0);
    arm->setMaxAccelerationScalingFactor(1.0);

    // PRATELEIRA: sequencia propria em espaco de juntas, com a IK custom.
    // MESA COMUM: caminho cartesiano de sempre, intocado.
    std::array<double, 5> shelf_q{};
    if (is_shelf && shelf_align_max_lateral_m_ > 0.0 && unreachable_bailout_enabled_ &&
        !goal_handle->get_goal()->final_attempt)
    {
        // 2026-11-12: ver shelf_align_max_lateral_m. Na passada final da
        // fila de alcance pega como sempre, do jeito que estiver.
        try {
            const auto tf_arm = tags_->tfBuffer()->lookupTransform(
                shelf_ik_reference_frame_, tag_frame, tf2::TimePointZero,
                tf2::durationFromSec(0.5));
            const double x = tf_arm.transform.translation.x;  // + = direita
            if (std::abs(x) > shelf_align_max_lateral_m_) {
                last_unreachable_target_ = Eigen::Vector3d(
                    x, tf_arm.transform.translation.y, tf_arm.transform.translation.z);
                last_failure_unreachable_ = true;
                last_suggested_shift_m_ = -x;  // base para a esquerda = x cresce
                last_pick_failure_reason_ = "shelf_desalinhada";
                retryable_failure = false;
                RCLCPP_WARN(
                    this->get_logger(),
                    "[%s] shelf: tag %+.0f mm de lado em %s (limite %.0f mm) — alinho "
                    "a base antes de pegar (sugestao %+.2f m).",
                    cycle_name.c_str(), x * 1000.0, shelf_ik_reference_frame_.c_str(),
                    shelf_align_max_lateral_m_ * 1000.0, -x);
                return false;
            }
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] shelf: sem TF %s <- %s para conferir o alinhamento (%s) — sigo.",
                cycle_name.c_str(), shelf_ik_reference_frame_.c_str(), tag_frame.c_str(),
                ex.what());
        }
    }
    if (is_shelf) {
        if (!approachShelfTarget(arm, tag_frame, cycle_name, goal_handle, shelf_q)) {
            retryable_failure = true;
            last_pick_failure_reason_ = "shelf_ik_ou_execucao_falhou";
            arm->setMaxVelocityScalingFactor(1.0);
            arm->setMaxAccelerationScalingFactor(1.0);
            return false;
        }
    } else {
        {
            // Degraus 1-2: IK custom por cima. 2026-08-28: o desfecho
            // distingue "alvo visto sem IK" (fila de alcance) das
            // falhas retentaveis de sempre.
            const TableApproachResult approach =
                approachTableTargetCustomIk(
                    arm, gripper, tag_frame, cycle_name, goal_handle);
            if (approach != TableApproachResult::kOk) {
                arm->setMaxVelocityScalingFactor(1.0);
                arm->setMaxAccelerationScalingFactor(1.0);
                switch (approach) {
                    case TableApproachResult::kNoTransform:
                        retryable_failure = true;
                        last_pick_failure_reason_ = "tag_perdida_na_aproximacao";
                        break;
                    case TableApproachResult::kMoveFailed:
                        retryable_failure = true;
                        last_pick_failure_reason_ = "execucao_custom_falhou";
                        break;
                    case TableApproachResult::kUnreachable:
                        handleTableUnreachable(cycle_name, goal_handle, retryable_failure);
                        break;
                    case TableApproachResult::kOk:
                        break;
                }
                return false;
            }
        }
    }
    arm->setMaxVelocityScalingFactor(1.0);
    arm->setMaxAccelerationScalingFactor(1.0);

    // Depois da fase 2 a ponta esta DENTRO do vao da prateleira. Qualquer
    // saida daqui para frente — falha ou sucesso — tem que desfazer o
    // caminho primeiro: planejar de dentro do vao direto para uma pose
    // nomeada (retry, home, pre_container) arrasta o braco pela estante.
    const auto leave_shelf_if_needed = [&]() {
        if (is_shelf) {
            (void)retreatFromShelf(arm, shelf_q, cycle_name, goal_handle);
        }
    };

    std::optional<manip_task_execution::GripperEffort::Sample> effort_before_close;
    if (effort_->enabled()) {
        effort_before_close = effort_->waitFresh(
            std::chrono::milliseconds(600));
        if (!effort_before_close) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Cannot verify grasp: gripper effort telemetry is unavailable");
            retryable_failure = true;
        last_pick_failure_reason_ = "sem_telemetria_garra";
            leave_shelf_if_needed();
            return false;
        }
    }

    publishStage(goal_handle, "closing_gripper");
    gripper->setStartStateToCurrentState();
    gripper->setNamedTarget("gripper_close");
    if (!motion_->planAndExecute(gripper, cycle_name + " close gripper")) {
        retryable_failure = true;
        last_pick_failure_reason_ = "garra_nao_fechou";
        // Verificacao adversarial 2026-08-10: o close falha por tolerancia
        // JUSTAMENTE quando o bloco esta entre os dedos — reabrir antes do
        // retry, senao o braco sobe carregando o bloco pincado e o proximo
        // gripper_open derruba o bloco no chassi.
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_open");
        (void)motion_->planAndExecute(gripper, cycle_name + " reopen after failed close");
        leave_shelf_if_needed();
        return false;
    }

    if (effort_->enabled()) {
        publishStage(goal_handle, "verifying_grasp");
        if (!effort_->verifyGrasp(*effort_before_close, cycle_name)) {
            retryable_failure = true;
        last_pick_failure_reason_ = "garra_vazia";
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] opening gripper after failed grasp verification",
                cycle_name.c_str());
            gripper->setStartStateToCurrentState();
            gripper->setNamedTarget("gripper_open");
            (void)motion_->planAndExecute(
                gripper,
                cycle_name + " reopen after failed grasp");
            leave_shelf_if_needed();
            return false;
        }
    }

    // 2026-10-19: pega CONFIRMADA — o bloco saiu da mesa, entao o
    // registro dele na memoria de slots (qualquer WS) deixa de valer;
    // sem isso o place via um obstaculo fantasma (e tag duplicada).
    // Usa a tag do GOAL (frame_to_pick pode ser o fallback_frame).
    {
        const std::string & picked_tag = goal_handle->get_goal()->tag_frame;
        std::size_t removed = 0;
        std::string err;
        if (!container_state_store_->removeTableSlotsForTag(picked_tag, &removed, &err)) {
            RCLCPP_WARN(
                this->get_logger(), "[SLOT] memoria: nao apaguei %s (%s).",
                picked_tag.c_str(), err.c_str());
        } else if (removed > 0) {
            RCLCPP_INFO(
                this->get_logger(), "[SLOT] memoria: %s removida (bloco pego).",
                picked_tag.c_str());
        }
    }

    // 2026-08-31 (pedido do operador): juntas NO FECHAMENTO da garra —
    // memoria para o place por juntas do no AMT1 (so mesa comum).
    if (!is_shelf) {
        last_grasp_joints_.clear();
        if (arm->getCurrentState(2.0)) {
            last_grasp_joints_ = arm->getCurrentJointValues();
            RCLCPP_INFO(
                this->get_logger(), "[%s] juntas da pega gravadas [%zu] para o place por juntas.",
                cycle_name.c_str(), last_grasp_joints_.size());
        }
    }

    // 2026-08-29 (pedido do operador): mesa comum — sobe na vertical com
    // o bloco antes de recolher (falha nao e' fatal: o bloco esta preso).
    if (!is_shelf) {
        (void)liftAfterGraspTable(arm, cycle_name, goal_handle);
    }

    // Caminho inverso com o bloco na garra: fase 1 -> pegar_obj_sh; o
    // transporte segue dali direto ao pre_container (2026-11-19).
    if (is_shelf && !retreatFromShelf(arm, shelf_q, cycle_name, goal_handle))
    {
        // O bloco JA esta na garra: nao pode virar retry (o proximo ciclo
        // abriria a garra em cima da prateleira) nem skip.
        object_still_grasped = true;
        retryable_failure = false;
        last_pick_failure_reason_ = "shelf_retorno_falhou";
        return false;
    }

    return runTransferWithRetry(
        arm,
        gripper,
        container_pose,
        cycle_name,
        goal_handle,
        is_shelf,
        object_still_grasped);
}
