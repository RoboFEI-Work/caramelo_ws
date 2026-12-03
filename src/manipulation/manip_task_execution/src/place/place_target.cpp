// Para onde o place vai: classifica o alvo (mesa, prateleira, container,
// tag), passa pelo waypoint da prateleira, escolhe o caminho da mesa comum
// (superficie livre -> slot pela camera) e aproxima alvos de TF pela IK
// propria. Tambem devolve o cubo ao container de bordo quando nao da para
// entregar.
#include "place_action_server.hpp"

bool PlaceActionServer::isContainerTarget(const std::string & target)
{
    if (target.size() <= 2 || target[0] != 'c' || target[1] != 't') {
        return false;
    }

    for (std::size_t i = 2; i < target.size(); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(target[i]))) {
            return false;
        }
    }

    return true;
}

bool PlaceActionServer::isTagTarget(const std::string & target)
{
    return target.rfind("tag_", 0) == 0;
}

bool PlaceActionServer::isTfPlaceTarget(const std::string & target)
{
    return isContainerTarget(target) || isTagTarget(target);
}

/// Pose de mesa que fica numa prateleira (entrega com waypoint).
bool PlaceActionServer::isShelfPlaceTarget(const std::string & target) const
{
    return std::find(
        shelf_table_poses_.begin(), shelf_table_poses_.end(),
        target) != shelf_table_poses_.end();
}

/// Waypoint obrigatorio da prateleira. Falhar aqui e falhar a entrega:
/// seguir direto para a pose de mesa bate na estante.
bool PlaceActionServer::goToShelfWaypoint(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & label)
{
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget(kShelfWaypointPose);
    return planAndExecuteShelfSlow(arm, label);
}

/// planAndExecute com a velocidade reduzida da prateleira (2026-10-27);
/// devolve os fatores a 1.0 (o resto do ciclo roda a 1.0).
bool PlaceActionServer::planAndExecuteShelfSlow(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & label)
{
    return motion_->planAndExecuteScaled(
        arm, "[SHELF] " + label, get_parameter("shelf_velocity_scaling").as_double(),
        get_parameter("shelf_acceleration_scaling").as_double());
}

/// Aproximacao final da entrega em alvo TF (ct*/tag_*) pela IK custom
/// (kDown, j5 alinhado ao yaw do frame alvo). Tentativa UNICA, sem
/// fallback para o MoveIt: falhou, o goal falha com o bloco na garra
/// (contrato falha_com_bloco_na_garra do chamador).
/// `target_tf` PRECISA estar no frame da base do braco
/// (ik_reference_frame_) e ja vir com o container_place_z_offset_ somado.
bool PlaceActionServer::approachPlaceTargetCustomIk(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const geometry_msgs::msg::TransformStamped & target_tf,
    const std::string & label)
{
    const Eigen::Vector3d target(
        target_tf.transform.translation.x,
        target_tf.transform.translation.y,
        target_tf.transform.translation.z);

    std::array<double, 5> q{};
    if (!manip_task_execution::solveIk(
            target,
            manip_task_execution::ToolDirection::kDown,
            0.0,
            q))
    {
        RCLCPP_ERROR(
            get_logger(),
            "[PLACE] IK propria nao achou solucao para [%.3f %.3f %.3f] "
            "em %s (%s).",
            target.x(), target.y(), target.z(),
            ik_reference_frame_.c_str(), label.c_str());
        return false;
    }

    // O TCP esta no eixo do joint5: trocar q5 pos-solve nao move a
    // ponta, so alinha a linha dos dedos ao yaw do alvo.
    const double target_yaw = manip_task_execution::projectedFrameYaw(
        Eigen::Quaterniond(
            target_tf.transform.rotation.w,
            target_tf.transform.rotation.x,
            target_tf.transform.rotation.y,
            target_tf.transform.rotation.z).toRotationMatrix());
    q[4] = manip_task_execution::computeWristForCubeYaw(target_yaw, q[0]);

    RCLCPP_INFO(
        get_logger(),
        "[PLACE] IK custom: alvo [%.3f %.3f %.3f] yaw=%.4f -> j "
        "[%.4f %.4f %.4f %.4f %.4f]",
        target.x(), target.y(), target.z(), target_yaw,
        q[0], q[1], q[2], q[3], q[4]);

    return motion_->moveToJoints(arm, q, label);
}

/// Fila de alcance (2026-08-28): o container/pilha foi VISTO e nenhum
/// candidato x inclinacao teve IK antes de qualquer movimento
/// (StackOutcome::kUnreachable). Com o bailout ligado e o goal ainda nao
/// sendo a tentativa final da estacao, o place sai cedo: pergunta a
/// reach_shift quantos cm de lado a base precisa andar (mesma IK, mesma
/// escada de inclinacao e mesma elevacao stack_pre_lift_m que a
/// aproximacao usa) e marca a falha como "alvo_fora_de_alcance" — SEM
/// fallback de mesa e SEM soltar; o chamador (runPlaceCycle) devolve o
/// cubo ao container de bordo e execute() responde skipped/unreachable.
/// Devolve false quando o caminho de sempre (fallback na mesa) deve
/// seguir: tentativa final, bailout desligado ou contradicao da IK.
bool PlaceActionServer::tryUnreachableBailout(
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const std::vector<double> & tilt_ladder_deg,
    const std::string & log_tag)
{
    const bool final_attempt = goal_handle->get_goal()->final_attempt;
    if (!unreachable_bailout_enabled_ || final_attempt) {
        RCLCPP_WARN(
            get_logger(),
            "[%s] alvo VISTO fora de alcance; %s — seguindo o caminho de sempre "
            "(fallback na mesa).",
            log_tag.c_str(),
            final_attempt ? "tentativa FINAL da estacao" : "unreachable_bailout_enabled=false");
        return false;
    }
    if (last_unreachable_targets_.empty()) {
        // Nao deveria acontecer (kUnreachable sempre guarda os alvos).
        RCLCPP_WARN(
            get_logger(),
            "[%s] fora de alcance sem alvos guardados — seguindo o caminho de sempre.",
            log_tag.c_str());
        return false;
    }

    publishStage(goal_handle, "unreachable_check");
    manip_task_execution::ReachShiftOptions opts;
    opts.candidates_m = unreachable_shift_candidates_m_;
    opts.tilts_rad = manip_task_execution::tiltLadderRad(tilt_ladder_deg);
    opts.q5_fixed = 0.0;
    opts.lift_m = stack_pre_lift_m_;
    opts.undershoot_margin_m = unreachable_shift_margin_m_;
    const manip_task_execution::ReachShiftResult shift =
        manip_task_execution::findBaseShiftForReach(last_unreachable_targets_, opts);
    const Eigen::Vector3d & first = last_unreachable_targets_.front();

    if (shift.reachable_now) {
        // Contradicao: a mesma IK, com a mesma escada e a mesma elevacao,
        // resolveu um dos alvos sem mover a base. Nao adia — segue o
        // fallback de sempre.
        RCLCPP_WARN(
            get_logger(),
            "[%s] reach_shift resolve o alvo [%.3f %.3f %.3f] SEM mover a base, "
            "mas a aproximacao nao achou IK. Seguindo o caminho de sempre.",
            log_tag.c_str(), first.x(), first.y(), first.z());
        return false;
    }

    last_failure_unreachable_ = true;
    last_suggested_shift_m_ = shift.shift_m;
    last_place_failure_reason_ = "alvo_fora_de_alcance";
    RCLCPP_WARN(
        get_logger(),
        "[%s] alvo VISTO em [%.3f %.3f %.3f] (%s, %zu candidato(s)) FORA DO ALCANCE. "
        "Sugestao de deslocamento da base: %+.2f m (%s; alvo deslocado "
        "[%.3f %.3f %.3f], inclinacao %.0f graus). Saindo cedo: sem fallback de "
        "mesa, devolvendo o bloco ao container de bordo (fila de alcance).",
        log_tag.c_str(), first.x(), first.y(), first.z(),
        ik_reference_frame_.c_str(), last_unreachable_targets_.size(),
        shift.shift_m,
        shift.shift_m == 0.0 ? "de lado nao resolve" :
        (shift.shift_m > 0.0 ? "esquerda" : "direita"),
        shift.shifted_target.x(), shift.shifted_target.y(), shift.shifted_target.z(),
        shift.tilt_rad * 180.0 / M_PI);
    return true;
}

bool PlaceActionServer::moveToPlaceTarget(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & /*gripper*/,
    const std::string & table_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    stack_lift_q_.reset();
    pp_ajuste_.reset();
    container_exit_pending_ = false;
    stack_arm_moved_ = false;
    container_arm_moved_ = false;
    surface_arm_moved_ = false;
    post_release_check_.reset();
    {
        const auto goal = goal_handle->get_goal();
        if (!goal->stack_on.empty()) {
            // 2026-10-21: o tipo do alvo vem do id da tag (tag de
            // referencia da pilha / cubo).
            const manip_task_execution::StackTargetKind kind =
                manip_task_execution::classifyStackTarget(
                    goal->stack_on, stack_reference_tag_ids_);
            if (isShelfPlaceTarget(table_pose)) {
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] empilhar na prateleira (%s) nao e suportado — place normal.",
                    table_pose.c_str());
            } else if (isPpSlot(goal->stack_on)) {
                // Mesa de precisao (2026-11-16): chegada em paradas com a
                // camera medindo o furo. Nunca cai na mesa comum: sem como
                // soltar no furo, o bloco volta ao pote de bordo e o
                // executor tenta depois (replanejamento).
                const StackOutcome out =
                    placeOnPpSlot(arm, goal->stack_on, table_pose, goal_handle);
                if (out == StackOutcome::kOk) {
                    return true;
                }
                if (out == StackOutcome::kUnreachable &&
                    tryUnreachableBailout(
                        goal_handle, std::vector<double>{}, "PP"))
                {
                    return false;
                }
                if (out == StackOutcome::kMoveFailed) {
                    last_place_failure_reason_ = "pp_movimento_falhou";
                    return false;
                }
                last_place_failure_reason_ =
                    pp_slot_ocupado_ == goal->stack_on ? "slot_ocupado" :
                    out == StackOutcome::kBaseNotSeen ? "slot_nao_visto" : "alvo_fora_de_alcance";
                last_failure_unreachable_ = true;
                last_suggested_shift_m_ = 0.0;
                stack_arm_moved_ = true;
                RCLCPP_WARN(
                    get_logger(),
                    "[PP] nao soltei em %s (%s) - devolvendo o bloco ao container de bordo.",
                    goal->stack_on.c_str(), last_place_failure_reason_.c_str());
                return false;
            } else {
                if (kind == manip_task_execution::StackTargetKind::kReference) {
                    RCLCPP_INFO(
                        get_logger(),
                        "[STACK] stack_on=%s e' a tag de referencia da pilha - primeiro cubo.",
                        goal->stack_on.c_str());
                }
                const StackOutcome out = placeStackedOnFrame(
                    arm, goal->stack_on, table_pose, goal_handle, kind, manip_task_execution::normalizedWs(goal->ws));
                if (out == StackOutcome::kOk) {
                    return true;
                }
                // Fila de alcance (2026-08-28): base VISTA, sem IK antes
                // de mover — sai cedo, sem fallback de mesa e sem soltar.
                if (out == StackOutcome::kUnreachable &&
                    tryUnreachableBailout(
                        goal_handle, stack_tilt_ladder_deg_, "STACK"))
                {
                    return false;
                }
                // 2026-10-21 (rodada 2): a tag de referencia (kReference,
                // tag 200) e' o MARCO da pilha - nao vista / sem alcance
                // NAO cai na mesa comum (a pilha inteira nasceria fora do
                // marco): o cubo volta ao container de bordo (unreachable,
                // sugestao 0).
                if ((out == StackOutcome::kBaseNotSeen || out == StackOutcome::kNoIk ||
                    out == StackOutcome::kUnreachable) && isReferenceKind(kind))
                {
                    last_place_failure_reason_ =
                        out == StackOutcome::kBaseNotSeen ? "base_nao_vista" :
                        out == StackOutcome::kNoIk ? "chegada_fora_da_tolerancia" :
                        "alvo_fora_de_alcance";
                    last_failure_unreachable_ = true;
                    last_suggested_shift_m_ = 0.0;
                    // Chegada reprovada: o braco esta na pre-pose acima
                    // da marca — a devolucao passa por pegar_obj antes.
                    if (out == StackOutcome::kNoIk) {
                        stack_arm_moved_ = true;
                    }
                    RCLCPP_WARN(
                        get_logger(),
                        "[STACK] marco da pilha (%s): nao empilhei sobre %s (%s) e NAO vou soltar "
                        "na mesa — devolvendo o bloco ao container de bordo (unreachable, "
                        "sugestao 0).",
                        goal->ws.c_str(), goal->stack_on.c_str(),
                        last_place_failure_reason_.c_str());
                    return false;
                }
                if (out == StackOutcome::kMoveFailed || !stack_fallback_to_table_) {
                    last_place_failure_reason_ = "empilhar_falhou";
                    return false;
                }
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] nao consegui empilhar sobre %s (%s) — soltando na mesa "
                    "normalmente (%s).",
                    goal->stack_on.c_str(),
                    out == StackOutcome::kBaseNotSeen ? "base nao vista" : "sem IK/chegada",
                    table_pose.c_str());
                // Volta a pegar_obj antes do caminho normal (o braco pode
                // estar em tag_direita/esquerda ou na pre-pose).
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                if (!motion_->planAndExecute(arm, "stack fallback return pegar_obj")) {
                    last_place_failure_reason_ = "empilhar_falhou";
                    return false;
                }
            }
        }
    }

    // Container por cor (2026-08-25): so em mesa comum WS_*, nunca junto
    // com empilhamento (o executor ja rejeita a combinacao).
    {
        const auto goal = goal_handle->get_goal();
        if (!goal->container_color.empty() && goal->stack_on.empty()) {
            const std::string cor = containerColorPt(goal->container_color);
            container_arm_moved_ = false;
            if (containerFrameForColor(goal->container_color).empty()) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] cor '%s' sem container fisico (RED|BLUE) — place normal.",
                    goal->container_color.c_str());
            } else if (isShelfPlaceTarget(table_pose) || isTfPlaceTarget(table_pose) ||
                manip_task_execution::normalizedWs(goal->ws).rfind("WS", 0) != 0)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] container por cor so em mesa comum WS_* (mesa '%s', ws '%s') "
                    "— place normal.",
                    table_pose.c_str(), goal->ws.c_str());
            } else {
                const StackOutcome out = placeIntoContainer(
                    arm, goal->container_color, table_pose, goal_handle);
                if (out == StackOutcome::kOk) {
                    return true;
                }
                // Fila de alcance (2026-08-28): container VISTO, sem IK
                // em nenhum candidato antes de mover — sai cedo, sem
                // fallback de mesa e sem soltar (28/08: o azul a
                // x=+0,20 m caia na mesa em silencio).
                if (out == StackOutcome::kUnreachable &&
                    tryUnreachableBailout(
                        goal_handle, container_tilt_ladder_deg_, "CONTAINER"))
                {
                    return false;
                }
                if (out == StackOutcome::kMoveFailed || !container_fallback_to_table_) {
                    last_place_failure_reason_ = "container_falhou";
                    return false;
                }
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] nao consegui soltar no container %s (%s) — soltando na "
                    "mesa normalmente (%s).",
                    cor.c_str(),
                    out == StackOutcome::kBaseNotSeen ? "nao visto" : "sem IK/chegada",
                    table_pose.c_str());
                if (container_arm_moved_) {
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    if (!motion_->planAndExecute(arm, "container fallback return pegar_obj")) {
                        last_place_failure_reason_ = "container_falhou";
                        return false;
                    }
                }
            }
        }
    }

    // Place normal na mesa (poses nomeadas do SRDF / slots MesaX.N e
    // prateleira): NAO tem conceito de alcance — as poses sao fixas em
    // juntas e sempre resolvem. A fila de alcance (2026-08-28) so vale
    // para container por cor e pilha, cujos alvos vem da camera.
    if (!isTfPlaceTarget(table_pose)) {
        if (isShelfPlaceTarget(table_pose)) {
            publishStage(goal_handle, "shelf_waypoint");
            if (!goToShelfWaypoint(arm, "place shelf waypoint before " + table_pose)) {
                RCLCPP_ERROR(
                    get_logger(),
                    "[PLACE] nao cheguei ao waypoint %s — abortando antes "
                    "de %s para nao bater na prateleira.",
                    kShelfWaypointPose, table_pose.c_str());
                return false;
            }
        }

        // Mesa comum de uma WS: superficie livre pela camera (2026-10-19); sem
        // entrega por ela, escolha de slot MesaX / MesaX.N pela camera
        // (2026-08-21). 2026-12-02: o operador pediu o slot pela camera e nao
        // a pose fixa depois da superficie (a limpeza tinha tirado esse passo).
        const auto goal = goal_handle->get_goal();
        std::string why;
        if (slotSelectionApplies(table_pose, goal->ws, &why)) {
            if (surface_place_enabled_) {
                const SurfaceOutcome out = placeWithSurfacePlanner(
                    arm, table_pose, manip_task_execution::normalizedWs(goal->ws), goal->tag_frame, goal_handle);
                if (out == SurfaceOutcome::kOk) {
                    return true;
                }
                if (out == SurfaceOutcome::kMoveFailed) {
                    last_place_failure_reason_ = "superficie_falhou";
                    return false;
                }
                if (out == SurfaceOutcome::kUnreachable &&
                    tryUnreachableBailout(goal_handle, surface_tilt_ladder_deg_, "SUPERFICIE"))
                {
                    return false;
                }
                RCLCPP_WARN(
                    get_logger(),
                    "[SUPERFICIE] sem entrega pela superficie (%s) — escolhendo o slot de %s "
                    "pela camera.", surfaceFailReason(out).c_str(), table_pose.c_str());
                if (surface_arm_moved_) {
                    publishStage(goal_handle, "surface_return_pegar_obj");
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    if (!motion_->planAndExecute(arm, "surface fallback return pegar_obj")) {
                        last_place_failure_reason_ = "superficie_falhou";
                        return false;
                    }
                    surface_arm_moved_ = false;
                }
            }
            return placeWithSlotSelection(
                arm, table_pose, manip_task_execution::normalizedWs(goal->ws), goal->tag_frame,
                goal_handle);
        }
        if (!isShelfPlaceTarget(table_pose)) {
            RCLCPP_INFO(
                get_logger(), "[SLOT] pose fixa '%s' (%s).", table_pose.c_str(), why.c_str());
        }

        if (!isShelfPlaceTarget(table_pose)) {
            // Mesa comum (pose unica): j2 por ultimo, como nos slots.
            std::array<double, 5> q{};
            if (manip_task_execution::ArmMotion::namedPoseJoints(arm, table_pose, q)) {
                return motion_->moveJointsLast(arm, q, {1}, "go " + table_pose);
            }
        }
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(table_pose);
        if (isShelfPlaceTarget(table_pose)) {
            return planAndExecuteShelfSlow(arm, "go " + table_pose);
        }
        return motion_->planAndExecute(arm, "go " + table_pose);
    }

    publishStage(goal_handle, "detecting_place_tag");
    tags_->waitForCameraStream("PLACE");

    // 2026-08-17: TODO o fluxo TF do place roda no frame da base do
    // braco (ik_reference_frame_) — e o frame da IK custom, e o lookup
    // inicial ja era feito nele (o log antigo dizia base_footprint por
    // engano).
    geometry_msgs::msg::TransformStamped target_tf;
    if (!tags_->waitFresh(
            ik_reference_frame_,
            table_pose,
            target_tf,
            std::chrono::milliseconds(5000),
            std::chrono::milliseconds(200),
            "place detect " + table_pose)) {
        return false;
    }

    publishStage(goal_handle, "place_pre_approach");

    constexpr double kTagXNearZero = 0.1;
    const double tag_x = target_tf.transform.translation.x;

    RCLCPP_INFO(
        get_logger(),
        "[PLACE] initial TF %s <- %s: x=%.4f y=%.4f z=%.4f",
        ik_reference_frame_.c_str(),
        table_pose.c_str(),
        target_tf.transform.translation.x,
        target_tf.transform.translation.y,
        target_tf.transform.translation.z);

    if (std::abs(tag_x) > kTagXNearZero) {
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");

        if (tag_x > 0.0) {
            arm->setNamedTarget("tag_direita");
            if (!motion_->planAndExecute(arm, "place go tag_direita")) {
                return false;
            }
        } else {
            arm->setNamedTarget("tag_esquerda");
            if (!motion_->planAndExecute(arm, "place go tag_esquerda")) {
                return false;
            }
        }
    }

    if (!sleepInterruptibly(std::chrono::milliseconds(1000))) {
        return false;
    }

    if (!tags_->waitFresh(
            ik_reference_frame_,
            table_pose,
            target_tf,
            std::chrono::milliseconds(3000),
            std::chrono::milliseconds(200),
            "place final " + table_pose)) {
        return false;
    }

    RCLCPP_INFO(
        get_logger(),
        "[PLACE] final TF %s <- %s: x=%.4f y=%.4f z=%.4f",
        ik_reference_frame_.c_str(),
        table_pose.c_str(),
        target_tf.transform.translation.x,
        target_tf.transform.translation.y,
        target_tf.transform.translation.z);

    // O mount do braco e translacao + yaw puro (eixos Z paralelos ao
    // base_footprint), entao o offset em Z vale identico neste frame.
    target_tf.transform.translation.z += container_place_z_offset_;

    publishStage(goal_handle, "place_final_approach");
    return approachPlaceTargetCustomIk(
        arm, target_tf, "place above " + table_pose);
}

/// Fila de alcance (2026-08-28): o alvo (container/pilha) esta fora do
/// alcance e o cubo ainda esta na garra — devolve-o ao container de
/// bordo de onde saiu, pelo caminho inverso da busca: pegar_obj (se o
/// braco saiu de la) -> pre_container -> <container_pose> -> abre a
/// garra -> pre_container -> pegar_obj. O yaml do container continua
/// occupied (o setEmpty so roda com entrega concluida), entao o proximo
/// PlaceTag deste bloco, depois do ajuste da base, volta a busca-lo la.
/// false = o cubo pode ter ficado na garra ou o braco fora de pegar_obj:
/// o chamador aborta como falha_com_bloco_na_garra (sem unreachable).
bool PlaceActionServer::returnCubeToOnboardContainer(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & container_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    RCLCPP_WARN(
        get_logger(),
        "[PLACE] alvo fora de alcance — devolvendo o bloco ao %s (yaml continua occupied).",
        container_pose.c_str());
    arm->setMaxAccelerationScalingFactor(1.0);

    if (container_arm_moved_ || stack_arm_moved_ || surface_arm_moved_) {
        // Braco em tag_direita/esquerda ou na pre-pose: volta ao caminho
        // validado (pegar_obj) antes de descer ao pote.
        publishStage(goal_handle, "returning_cube_pegar_obj");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (!motion_->planAndExecute(arm, "return cube: pegar_obj")) {
            return false;
        }
    }

    publishStage(goal_handle, "returning_cube_pre_container");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pre_container");
    if (!motion_->planAndExecute(arm, "return cube: pre_container")) {
        return false;
    }

    publishStage(goal_handle, "returning_cube_container");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget(container_pose);
    if (!motion_->planAndExecute(arm, "return cube: " + container_pose)) {
        return false;
    }

    publishStage(goal_handle, "returning_cube_opening_gripper");
    gripper->setStartStateToCurrentState();
    // 2026-11-16 (pedido do operador): garra larga so' no home, ao
    // empilhar e ao olhar o container da mesa. No pote de bordo
    // os dedos largos esbarram nos vizinhos: volta a gripper_open.
    gripper->setNamedTarget("gripper_open");
    if (!motion_->planAndExecute(gripper, "return cube: open gripper")) {
        RCLCPP_ERROR(
            get_logger(),
            "[PLACE] a garra nao abriu dentro do %s — o bloco pode continuar na garra.",
            container_pose.c_str());
        return false;
    }
    // Conferencia so pelo valor ABSOLUTO do esforco (base zero, mesmo
    // padrao da saida do container da mesa): garra ainda carregada
    // depois de abrir = o bloco pode nao ter ficado no pote. Apenas
    // WARN — nada aqui reprova a devolucao.
    if (effort_->enabled()) {
        const auto sample = effort_->waitFresh(std::chrono::milliseconds(600));
        if (sample) {
            manip_task_execution::GripperEffort::Sample zero = *sample;
            zero.motor6 = 0.0;
            zero.motor7 = 0.0;
            if (effort_->verifyGrasp(zero, "RETURN-CUBE")) {
                RCLCPP_WARN(
                    get_logger(),
                    "[PLACE] esforco da garra ainda alto depois de abrir no %s — o bloco "
                    "pode nao ter ficado no container de bordo.",
                    container_pose.c_str());
            }
        } else {
            RCLCPP_WARN(
                get_logger(),
                "[PLACE] sem telemetria de esforco para conferir a devolucao — seguindo.");
        }
    }

    publishStage(goal_handle, "returning_cube_pre_container_out");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pre_container");
    if (!motion_->planAndExecute(arm, "return cube: pre_container (saida)")) {
        return false;
    }

    publishStage(goal_handle, "returning_cube_pegar_obj_final");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pegar_obj");
    if (!motion_->planAndExecute(arm, "return cube: pegar_obj (final)")) {
        return false;
    }
    RCLCPP_INFO(
        get_logger(),
        "[PLACE] bloco devolvido ao %s; braco em pegar_obj — pronto para o ajuste da base.",
        container_pose.c_str());
    return true;
}
