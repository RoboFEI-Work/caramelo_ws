// Ciclo de vida do goal do place: aceitar/cancelar, feedback de stage, lock
// do manipulador, execute() e runPlaceCycle (tirar o cubo do container de
// bordo, ir ao alvo, soltar, voltar e gravar onde soltou).
#include "place_action_server.hpp"

void PlaceActionServer::publishStage(
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle, const std::string & stage)
{
    manip_task_execution::publishStage<PlaceTag>(get_logger(), "[PLACE]", goal_handle, stage);
}

bool PlaceActionServer::sleepInterruptibly(std::chrono::milliseconds duration)
{
    return manip_task_execution::sleepInterruptibly(
        duration, [this]() {return cancellationRequested();});
}

bool PlaceActionServer::cancellationRequested() const
{
    return cancel_requested_.load();
}

void PlaceActionServer::releaseExecutionResources()
{
    status_->active(false);
    status_->label("");
    publishSurfaceObserve(false);
    // AUDITORIA 31/08 (espelho do pick, item 2.6): NAO zerar os MGIs —
    // manter um vivo preserva o CurrentStateMonitor aquecido e evita, a
    // CADA goal, re-parse do URDF (MBs) + ~10 endpoints DDS criados e
    // destruidos que TODOS os peers (Pi incluida) precisam rastrear.
    cancel_requested_.store(false);
    execution_lock_->release();
}

rclcpp_action::GoalResponse PlaceActionServer::handle_goal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const PlaceTag::Goal> goal)
{
    if (goal->tag_frame.empty() || goal->table_pose.empty()) {
        RCLCPP_WARN(
            get_logger(),
            "Rejecting PLACE goal: tag_frame and table_pose are required");
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!execution_lock_->tryAcquire()) {
        RCLCPP_WARN(
            get_logger(),
            "Rejecting PLACE for '%s': manipulator is busy",
            goal->tag_frame.c_str());
        return rclcpp_action::GoalResponse::REJECT;
    }

    cancel_requested_.store(false);
    RCLCPP_INFO(
        get_logger(),
        "Received place goal tag=%s table=%s ws=%s stack_on=%s container_color=%s "
        "wall_sides=%s final_attempt=%s base_shift_total=%+.3f",
        goal->tag_frame.c_str(),
        goal->table_pose.c_str(),
        goal->ws.c_str(),
        goal->stack_on.empty() ? "-" : goal->stack_on.c_str(),
        goal->container_color.empty() ? "-" : goal->container_color.c_str(),
        goal->wall_sides.empty() ? "-" : goal->wall_sides.c_str(),
        goal->final_attempt ? "true" : "false",
        base_shift_total_.load(std::memory_order_relaxed));
    if (!goal->container_color.empty() &&
        goal->container_color != "RED" && goal->container_color != "BLUE")
    {
        RCLCPP_WARN(
            get_logger(),
            "container_color '%s' desconhecida (esperado RED|BLUE) — place na mesa.",
            goal->container_color.c_str());
    }
    if (!goal->container_color.empty() && !goal->stack_on.empty()) {
        RCLCPP_WARN(
            get_logger(),
            "container_color e stack_on juntos: empilhar tem precedencia, container ignorado.");
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PlaceActionServer::handle_cancel(
    const std::shared_ptr<GoalHandlePlaceTag>)
{
    RCLCPP_WARN(get_logger(), "PLACE cancellation requested");
    cancel_requested_.store(true);
    motion_->stop();
    return rclcpp_action::CancelResponse::ACCEPT;
}

void PlaceActionServer::handle_accepted(
    const std::shared_ptr<GoalHandlePlaceTag> goal_handle)
{
    std::thread{
        std::bind(
            &PlaceActionServer::execute,
            this,
            std::placeholders::_1),
        goal_handle
    }.detach();
}

void PlaceActionServer::execute(
    const std::shared_ptr<GoalHandlePlaceTag> goal_handle)
{
    // 2026-11-17 (AMT travou no robo, 15h48): o ExecutionGuard e' solto ANTES de o
    // resultado sair, entao o pedido seguinte pode chegar (33 ms depois) com este
    // execute ainda destruindo as MoveGroupInterface; o novo ficou preso para sempre
    // criando a do gripper. Este lock e' o 1o local: so' e' solto depois de TUDO
    // deste execute ser destruido. (Hipotese: nao deu para tirar a pilha do processo.)
    std::lock_guard<std::mutex> escopo_do_execute(execute_scope_mutex_);
    ExecutionGuard execution_guard(*this);
    status_->active(true);
    const auto goal = goal_handle->get_goal();
    {
        std::string destino;
        if (!goal->container_color.empty()) {
            destino = " no container " + containerColorPt(goal->container_color);
        } else if (!goal->stack_on.empty()) {
            destino = " em cima de " + manip_task_execution::tagLabelName(goal->stack_on);
        }
        status_->label(
            "COLOCANDO " + manip_task_execution::tagLabelName(goal->tag_frame) + destino +
            (goal->ws.empty() ? std::string() : "  |  " + goal->ws));
    }

    // Fila de alcance (2026-08-28): estado por goal, zerado ANTES de
    // qualquer saida (o cancel antes de comecar tambem preenche o result).
    last_failure_unreachable_ = false;
    last_suggested_shift_m_ = 0.0;
    last_unreachable_targets_.clear();
    stack_arm_moved_ = false;
    container_arm_moved_ = false;
    surface_arm_moved_ = false;
    post_release_check_.reset();

    auto result =
        std::make_shared<PlaceTag::Result>();

    // Fila de alcance: os campos de alcance saem preenchidos em TODOS os
    // desfechos (0/false por default). unreachable so e verdadeiro sem
    // entrega — o executor adia o objeto quando o ve. target_x/y ficam
    // como diagnostico sempre que a aproximacao chegou a montar alvos.
    const auto fill_reach_fields = [this, &result](bool physical_success)
        {
            result->unreachable = !physical_success && last_failure_unreachable_;
            result->suggested_base_shift_m =
                result->unreachable ?
                static_cast<float>(last_suggested_shift_m_) : 0.0f;
            if (!last_unreachable_targets_.empty()) {
                result->target_x = static_cast<float>(last_unreachable_targets_.front().x());
                result->target_y = static_cast<float>(last_unreachable_targets_.front().y());
            } else {
                result->target_x = 0.0f;
                result->target_y = 0.0f;
            }
        };

    const auto finish_failure =
        [this, &goal_handle, &result, &execution_guard, &fill_reach_fields](
            const std::string & message)
        {
            result->success = false;
            result->fail_reason = last_place_failure_reason_;
            fill_reach_fields(false);
            execution_guard.release();
            if (cancellationRequested() || goal_handle->is_canceling()) {
                result->message = "Place cancelado: " + message;
                goal_handle->canceled(result);
            } else {
                result->message = message;
                goal_handle->abort(result);
            }
        };
    const auto finish_skip =
        [this, &goal_handle, &result, &execution_guard, &fill_reach_fields](
            const std::string & message)
        {
            result->success = true;
            result->skipped = true;  // item 2.5: contrato explicito
            result->fail_reason = "tag_nao_esta_em_container";
            result->message = message;
            fill_reach_fields(true);
            publishStage(goal_handle, "skipped_missing_container_tag");
            execution_guard.release();
            goal_handle->succeed(result);
        };

    if (cancellationRequested() || goal_handle->is_canceling()) {
        finish_failure("canceled before execution started");
        return;
    }

    last_place_failure_reason_.clear();
    last_surface_summary_.clear();
    reloadSlotParameters();
    reloadSurfaceParameters();
    pegar_obj_arrival_time_.reset();
    last_slot_decision_.reset();
    container_plane_z_.reset();

    // Auditoria 2026-08-07, item 1.2: resolver o container ANTES de
    // construir os MoveGroupInterfaces — o caminho de skip deixa de pagar
    // 1-2s de conexao e de segurar o flock do braco a toa.
    std::string container_pose;
    std::string lookup_error;
    if (!container_state_store_->findContainerByTag(
            goal->tag_frame,
            &container_pose,
            &lookup_error))
    {
        if (skip_missing_place_tag_) {
            finish_skip("Place pulado: tag '" + goal->tag_frame +
                "' nao esta em nenhum container ocupado: " + lookup_error);
            return;
        }
        result->success = false;
        result->message = "Place failed: could not resolve container for tag '" +
            goal->tag_frame + "' from yaml: " + lookup_error;
        finish_failure(result->message);
        return;
    }

    auto arm = motion_->interfaceFor("arm");
    auto gripper = motion_->interfaceFor("gripper");
    if (!arm || !gripper) {
        result->success = false;
        result->message =
            "Place failed: move_group indisponivel (MoveGroupInterface nao "
            "conectou em 15s) — stack de manipulacao no ar?";
        finish_failure(result->message);
        return;
    }
    motion_->setActive(arm, gripper);
    publishContainerPlaneZ(arm, goal);

    arm->setPoseReferenceFrame("base_footprint");
    arm->setPlanningTime(15.0);
    arm->setNumPlanningAttempts(20);
    arm->setMaxVelocityScalingFactor(1.0);
    arm->setMaxAccelerationScalingFactor(1.0);
    gripper->setMaxVelocityScalingFactor(1.0);
    gripper->setMaxAccelerationScalingFactor(1.0);

    const bool success =
        runPlaceCycle(
            arm,
            gripper,
            container_pose,
            goal->table_pose,
            goal_handle);

    // Fallback do contrato 2.5: nenhuma falha sai sem causa nomeada —
    // portas genericas de plan/execute viram "ik_ou_execucao_falhou".
    if (!success && last_place_failure_reason_.empty()) {
        last_place_failure_reason_ = "ik_ou_execucao_falhou";
    }
    // Fila de alcance (2026-08-28): saida cedo (alvo visto, sem IK, ainda
    // nao e a tentativa final, cubo ja devolvido ao container de bordo) —
    // vira skip com unreachable=true; o executor desloca a base e pede
    // este place de novo. Nunca chama setEmpty (o yaml continua occupied).
    const bool unreachable_bailout =
        !success && last_failure_unreachable_ &&
        unreachable_bailout_enabled_ && !goal->final_attempt;

    // Verificacao adversarial 2026-08-10: gravar o yaml ANTES de
    // responder um cancel tardio — entrega concluida com cancel na saida
    // deixava o container marcado 'occupied' com ele ja vazio.
    bool state_write_success = true;
    std::string state_write_error;
    if (success) {
        state_write_success =
            container_state_store_->setEmpty(container_pose, &state_write_error);
        if (!state_write_success) {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to update container state file %s: %s",
                container_state_file_.c_str(),
                state_write_error.c_str());
        }
    }

    if (cancellationRequested() || goal_handle->is_canceling()) {
        if (!success) {
            finish_failure("canceled during place cycle");
            return;
        }
        result->success = true;
        result->message = "Place completed (cancel recebido apos a entrega)";
        fill_reach_fields(true);
        execution_guard.release();
        goal_handle->canceled(result);
        return;
    }

    // Item 2.9 (espelho do pick): sucesso FISICO manda — falha de I/O do
    // yaml vira WARN + flag na mensagem, nunca aborta entrega feita.
    std::string slot_suffix;
    if (success && last_slot_decision_) {
        char buf[96];
        std::snprintf(
            buf, sizeof(buf), " [slot=%s margem=%+.1fcm]",
            last_slot_decision_->slot.c_str(), last_slot_decision_->margin * 100.0);
        slot_suffix = buf;
    }
    // Superficie livre (2026-10-21): motivo estruturado do planejador
    // (ex.: "sem_espaco: validas 0 (rejeitadas: borda 1200, ...)") na
    // mensagem, tenha o place caido nas poses fixas ou falhado.
    if (!last_surface_summary_.empty()) {
        slot_suffix += " [superficie: " + last_surface_summary_ + "]";
    }
    result->success = success;
    fill_reach_fields(success);
    if (success && state_write_success) {
        result->message = "Place completed" + slot_suffix;
    } else if (success && !state_write_success) {
        result->message =
            "Place completed (AVISO: falha ao gravar container yaml: " +
            state_write_error + ")" + slot_suffix;
        RCLCPP_WARN(
            get_logger(),
            "Place fisicamente OK mas o yaml de containers nao gravou: %s",
            state_write_error.c_str());
    } else {
        result->fail_reason = last_place_failure_reason_;
        result->message = "Place failed (" + last_place_failure_reason_ + ")" + slot_suffix;
    }

    if (result->success)
    {
        publishStage(goal_handle, "done");
        execution_guard.release();
        goal_handle->succeed(result);
    }
    else if (unreachable_bailout)
    {
        // Fila de alcance: nao e falha — o cubo esta de volta no
        // container de bordo e o executor desloca a base e volta.
        // success=true + skipped=true + unreachable=true (+ sugestao).
        publishStage(goal_handle, "skipped_unreachable");
        result->success = true;
        result->skipped = true;
        result->fail_reason = last_place_failure_reason_;
        char shift_txt[32];
        std::snprintf(
            shift_txt, sizeof(shift_txt), "%+.2f", last_suggested_shift_m_);
        result->message =
            "Place pulado: alvo visto mas fora de alcance (bloco devolvido ao " +
            container_pose + "; sugestao base " + std::string(shift_txt) + " m)";
        execution_guard.release();
        goal_handle->succeed(result);
    }
    else
    {
        finish_failure(result->message);
    }
}

bool PlaceActionServer::runPlaceCycle(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string& container_pose,
    const std::string& table_pose,
    const std::shared_ptr<GoalHandlePlaceTag>& goal_handle)
{
    const auto goal = goal_handle->get_goal();
    const std::string place_ws = manip_task_execution::normalizedWs(goal->ws);

    // 2026-11-03: EMPILHAR - olha a base da pilha de garra vazia antes
    // de ir ao container (preObserveStackBase). Mesmos casos que chegam
    // ao placeStackedOnFrame com leitura de camera: nao vale para prateleira.
    stack_preseen_base_.reset();
    container_preseen_.reset();
    // 2026-11-09: a garra abre ANTES de olhar a base (ela ia abrir logo
    // em seguida de qualquer jeito).
    publishStage(goal_handle, "opening_gripper");
    gripper->setStartStateToCurrentState();
    // 2026-11-16 (pedido do operador): garra larga so' quando vai olhar a
    // base da pilha (stack_on) ou o container da mesa; place comum abre
    // em gripper_open.
    const bool garra_larga = !goal->stack_on.empty() || !goal->container_color.empty();
    gripper->setNamedTarget(garra_larga ? "gripper_full_open" : "gripper_open");
    if (!motion_->planAndExecute(gripper, "open gripper")) {
        return false;
    }
    if (stack_observe_before_pick_ && !goal->stack_on.empty() &&
        !isShelfPlaceTarget(table_pose))
    {
        // Slot da PP: tag no tampo, como a de referencia da pilha.
        const bool pp_slot = isPpSlot(goal->stack_on);
        const manip_task_execution::StackTargetKind kind = pp_slot ?
            manip_task_execution::StackTargetKind::kReference :
            manip_task_execution::classifyStackTarget(goal->stack_on, stack_reference_tag_ids_);
        if (!preObserveStackBase(arm, goal->stack_on, kind, goal_handle, pp_slot)) {
            return false;  // cancelado
        }
        if (last_failure_unreachable_) {
            return false;  // PP fora do eixo: a base anda antes; o bloco continua no pote
        }
    }

    // 2026-11-12: CONTAINER POR COR - acha o container e resolve a IK de
    // garra vazia antes de pegar o bloco (mesma ideia do preObserveStackBase).
    // Fora de alcance: sai pela fila de alcance SEM pegar nem devolver o bloco.
    if (container_observe_before_pick_ && !goal->container_color.empty() &&
        goal->stack_on.empty() &&
        !containerFrameForColor(goal->container_color).empty() &&
        !isShelfPlaceTarget(table_pose) && !isTfPlaceTarget(table_pose) &&
        manip_task_execution::normalizedWs(goal->ws).rfind("WS", 0) == 0)
    {
        const std::string cor = containerColorPt(goal->container_color);
        publishStage(goal_handle, "container_pre_observe");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (motion_->planAndExecute(arm, "go pegar_obj (olhar o container)")) {
            container_arm_moved_ = false;
            const StackOutcome out = placeIntoContainer(
                arm, goal->container_color, table_pose, goal_handle, /*dry_run=*/true);
            if (cancellationRequested()) {
                return false;
            }
            if (out == StackOutcome::kUnreachable &&
                tryUnreachableBailout(
                    goal_handle, container_tilt_ladder_deg_, "CONTAINER"))
            {
                return false;  // bloco continua no container de bordo
            }
            if (out != StackOutcome::kOk) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] nao achei/resolvi o container de garra vazia — releio com o bloco.");
            }
        } else {
            RCLCPP_WARN(
                get_logger(),
                "[CONTAINER] nao cheguei a pegar_obj para olhar o container — leio depois de pegar.");
        }
    }

    // 2026-11-12 (pedido do operador): a garra larga (full_open) e' so'
    // para enxergar; de garra vazia indo ao pre_container volta a
    // gripper_open (dedos largos esbarram no container de bordo).
    // 2026-11-26 (operador): a garra volta a gripper_open NO CAMINHO para o
    // pre_container (arm_with_gripper). Sem o grupo, ou se falhar: como antes.
    publishStage(goal_handle, "going_pre_container");
    if (!motion_->moveArmWithGripper("pre_container", "go pre_container")) {
        publishStage(goal_handle, "gripper_open_before_pre_container");
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_open");
        if (!motion_->planAndExecute(gripper, "gripper_open antes do pre_container")) {
            RCLCPP_WARN(get_logger(), "[PLACE] garra nao voltou a gripper_open antes do pre_container — sigo.");
        }

        publishStage(goal_handle, "going_pre_container");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pre_container");
        if (!motion_->planAndExecute(arm, "go pre_container")) {
            return false;
        }
    }

    publishStage(goal_handle, "going_container");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget(container_pose);
    if (!motion_->planAndExecute(arm, "go " + container_pose)) {
        return false;
    }

    publishStage(goal_handle, "closing_gripper");
    gripper->setStartStateToCurrentState();
    gripper->setNamedTarget("gripper_close");
    if (!motion_->planAndExecute(gripper, "close gripper")) {
        last_place_failure_reason_ = "garra_nao_fechou";
        return false;
    }

    publishStage(goal_handle, "returning_pre_container");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pre_container");
    if (!motion_->planAndExecute(arm, "return pre_container")) {
        last_place_failure_reason_ = "falha_com_bloco_na_garra";
        return false;
    }

    // Pedido do operador 2026-08-15: na PRATELEIRA o pegar_obj entre o
    // pre_container e o pirocao e desnecessario — vai direto
    // pre_container -> pirocao -> MesaSh. Mesa comum mantem o caminho
    // validado com pegar_obj.
    if (!isShelfPlaceTarget(table_pose)) {
        publishStage(goal_handle, "going_pegar_obj");
        std::array<double, 5> q_home{};
        const bool home_ok = manip_task_execution::ArmMotion::namedPoseJoints(arm, "pegar_obj", q_home) ?
            motion_->moveJointsLast(arm, q_home, {0}, "go pegar_obj") :
            [&]() {
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                return motion_->planAndExecute(arm, "go pegar_obj");
            }();
        if (!home_ok) {
            last_place_failure_reason_ = "falha_com_bloco_na_garra";
            return false;
        }
        pegar_obj_arrival_time_ = this->get_clock()->now();
    }

    arm->setMaxAccelerationScalingFactor(1.0);
    
    publishStage(goal_handle, "going_table");
    if (!moveToPlaceTarget(arm, gripper, table_pose, goal_handle)) {
        // Fila de alcance (2026-08-28): alvo visto fora de alcance — o
        // cubo volta ao container de bordo antes de o goal sair como
        // skipped/unreachable (execute()). Se a devolucao falhar, vira a
        // falha de sempre (abort com o bloco na garra), sem unreachable.
        if (last_failure_unreachable_) {
            if (!returnCubeToOnboardContainer(arm, gripper, container_pose, goal_handle)) {
                last_failure_unreachable_ = false;
                last_place_failure_reason_ = "falha_com_bloco_na_garra";
            }
            return false;
        }
        if (last_place_failure_reason_.empty()) {
            last_place_failure_reason_ = "falha_com_bloco_na_garra";
        }
        return false;
    }
    arm->setMaxAccelerationScalingFactor(1.0);
    

    {
        publishStage(goal_handle, "opening_gripper_final");
        gripper->setStartStateToCurrentState();
        // 2026-11-17 (pedido do operador): na ENTREGA sempre gripper_open,
        // tambem na PP e na pilha (em 16/11 soltava largo com stack_on; na
        // PP os dedos largos esbarram nos blocos vizinhos).
        // 2026-11-17 (pedido do operador): DENTRO do container da mesa (por
        // cor) a garra solta em open_ct (as duas juntas em 0, caramelo.srdf)
        // e SO' ali. container_exit_pending_ = placeIntoContainer chegou.
        if (!(container_exit_pending_ && gripper->setNamedTarget("open_ct"))) {
            if (container_exit_pending_) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] pose 'open_ct' nao existe na SRDF carregada (relancar o "
                    "move_group?) - solto em gripper_open.");
            }
            gripper->setNamedTarget("gripper_open");
        }
        if (!motion_->planAndExecute(gripper, "open gripper final")) {
            last_place_failure_reason_ = "garra_nao_abriu_no_destino";
            return false;
        }
    }
    // 2026-10-19: o bloco tem morada nova (mesa, superficie, pilha ou
    // container) — o registro antigo dele em QUALQUER WS morre antes de
    // gravar o novo, senao vira obstaculo fantasma na outra mesa.
    if (slot_memory_enabled_ && !goal->tag_frame.empty()) {
        std::size_t removed = 0;
        std::string err;
        if (!container_state_store_->removeTableSlotsForTag(goal->tag_frame, &removed, &err)) {
            RCLCPP_WARN(get_logger(), "[SLOT] memoria: nao apaguei %s (%s).", goal->tag_frame.c_str(), err.c_str());
        } else if (removed > 0) {
            RCLCPP_INFO(get_logger(), "[SLOT] memoria: %zu registro(s) antigo(s) de %s removido(s) (bloco realocado).", removed, goal->tag_frame.c_str());
        }
    }
    recordSlotUsed(arm, place_ws, goal->tag_frame);

    // Soltou DENTRO do container (pedido do operador 25/08): os dedos
    // abertos batiam na parede e empurravam o container ao recolher.
    // Fecha a garra, sobe na vertical (j2/j3 ate' a pose de elevacao) e
    // so' depois volta a pegar_obj — j2/j3 primeiro, o resto em seguida.
    // Melhor esforco: o bloco ja' foi entregue.
    if (container_exit_pending_) {
        container_exit_pending_ = false;
        if (container_close_gripper_on_exit_) {
            std::optional<manip_task_execution::GripperEffort::Sample> base;
            if (effort_->enabled()) {
                base = effort_->waitFresh(std::chrono::milliseconds(600));
            }
            publishStage(goal_handle, "container_closing_gripper");
            gripper->setStartStateToCurrentState();
            const std::map<std::string, double> jt{
                {"manip_joint6", container_exit_gripper_position_},
                {"manip_joint7", container_exit_gripper_position_}};
            gripper->setJointValueTarget(jt);
            if (!motion_->planAndExecute(gripper, "close gripper after container release")) {
                RCLCPP_WARN(get_logger(), "[CONTAINER] garra nao fechou apos soltar — saindo assim mesmo.");
            } else if (effort_->enabled() && base) {
                // Receio do operador (25/08): fechar pode pegar o bloco de
                // volta. O esforco da garra denuncia: se carregou, reabre
                // (o bloco cai de novo no container) e sai com a garra aberta.
                publishStage(goal_handle, "container_verifying_empty");
                // So' o valor ABSOLUTO conta: a leitura de base logo apos
                // abrir ainda pode trazer o esforco da pega anterior
                // (1,09 Nm visto em 25/08) e mascarar uma re-pega.
                manip_task_execution::GripperEffort::Sample zero = *base;
                zero.motor6 = 0.0;
                zero.motor7 = 0.0;
                if (effort_->verifyGrasp(zero, "CONTAINER-EXIT")) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] a garra pegou o bloco de volta ao fechar — reabrindo e "
                        "saindo com a garra aberta.");
                    gripper->setStartStateToCurrentState();
                    gripper->setNamedTarget("gripper_open");
                    (void)motion_->planAndExecute(gripper, "reopen after regrasp in container");
                }
            }
        }
        if (stack_lift_q_) {
            publishStage(goal_handle, "container_lift_after_release");
            if (!motion_->moveToJoints(arm, *stack_lift_q_, "container lift after release")) {
                RCLCPP_WARN(get_logger(), "[CONTAINER] subida vertical apos soltar falhou — recolhendo direto.");
            }
            stack_lift_q_.reset();
        }
        std::array<double, 5> q_rest{};
        if (manip_task_execution::ArmMotion::namedPoseJoints(arm, "pegar_obj", q_rest)) {
            publishStage(goal_handle, "returning_pegar_obj_final");
            if (!motion_->moveJointsFirst(arm, q_rest, {1, 2}, "return pegar_obj after container")) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Entrega no container concluida mas o retorno a pegar_obj falhou — "
                    "braco pode estar estendido sobre a mesa.");
            }
            return true;
        }
        // sem juntas de pegar_obj: cai no retorno generico abaixo
    }

    // Empilhou: sobe na vertical ate a pre-pose antes de recolher, para
    // nao arrastar a pilha com a garra aberta. Melhor esforco.
    if (stack_lift_q_) {
        publishStage(goal_handle, "stack_lift_after_release");
        if (!motion_->moveToJoints(arm, *stack_lift_q_, "stack lift after release")) {
            RCLCPP_WARN(
                get_logger(),
                "[STACK] subida apos soltar falhou — recolhendo direto.");
        }
        stack_lift_q_.reset();
    }

    // 2026-11-26: PP - confere onde o cubo caiu e, fora do furo, empurra com
    // os dedos. Melhor esforco: o bloco ja' foi entregue.
    if (pp_ajuste_) {
        ppAjustarCubo(arm, gripper, goal->tag_frame, goal_handle);
        pp_ajuste_.reset();
    }

    // 2026-10-21: verificacao apos soltar na pilha/referencia - le a tag
    // do cubo solto de cima e grava onde ele ficou (so' mede).
    if (post_release_check_ && stack_verify_after_release_) {
        verifyStackedCube(arm, goal->tag_frame, place_ws, goal_handle);
        post_release_check_.reset();
    }

    // Caminho inverso na prateleira (pedido do operador 2026-08-17):
    // sair pelo waypoint pirocao e PARAR nele — sem voltar a pegar_obj.
    // O proximo movimento da task (home/pre_container) parte do waypoint.
    // Melhor esforco — o bloco ja foi entregue, nada aqui reprova a
    // entrega.
    if (isShelfPlaceTarget(table_pose)) {
        publishStage(goal_handle, "returning_shelf_waypoint_final");
        if (!goToShelfWaypoint(
                arm, "place shelf waypoint after " + table_pose)) {
            RCLCPP_ERROR(
                get_logger(),
                "Entrega concluida mas o retorno ao waypoint %s falhou — "
                "braco pode estar estendido sobre a prateleira.",
                kShelfWaypointPose);
            return true;
        }
        // 2026-11-28 (operador: "quando ele volta do pirocao ele esta indo muito
        // rapido e ta arriscado quebrar algo"): o proximo no' (pick, home do BT,
        // outro place) saia do pirocao esticado a 1.0. Recolhe aqui ate' home na
        // velocidade da prateleira; falha nao reprova a entrega ja' feita.
        publishStage(goal_handle, "returning_home_shelf_slow");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("home");
        if (!planAndExecuteShelfSlow(arm, "place shelf home depois do " + std::string(kShelfWaypointPose))) {
            RCLCPP_WARN(
                get_logger(), "Entrega concluida; o recolhimento lento %s -> home falhou "
                "(o proximo movimento parte do %s).", kShelfWaypointPose, kShelfWaypointPose);
        }
        return true;
    }

    publishStage(goal_handle, "returning_pegar_obj_final");
    std::array<double, 5> q_home{};
    const bool home_ok = manip_task_execution::ArmMotion::namedPoseJoints(arm, "pegar_obj", q_home) ?
        motion_->moveJointsLast(arm, q_home, {0}, "return pegar_obj") :
        [&]() {
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("pegar_obj");
            return motion_->planAndExecute(arm, "return pegar_obj");
        }();
    if (!home_ok) {
        // Verificacao adversarial 2026-08-10: a entrega JA aconteceu (a
        // garra abriu no destino) — reportar falha aqui corrompia o yaml
        // (container ficava 'occupied' vazio). Conta como sucesso e so
        // avisa que o braco pode ter ficado estendido.
        RCLCPP_ERROR(
            get_logger(),
            "Entrega concluida mas o retorno a pegar_obj falhou — braco "
            "pode estar estendido sobre a mesa.");
    }

    return true;
}
