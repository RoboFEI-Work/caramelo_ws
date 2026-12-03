// Ciclo de vida do goal do pick: aceitar/cancelar, feedback de stage, espera
// interrompivel, lock do manipulador e o execute(), que chama runPickCycle e
// monta o resultado (sucesso, motivo da falha, unreachable, sugestao de
// deslocamento da base).
#include "pick_action_server.hpp"

void PickActionServer::publishStage(
    const std::shared_ptr<GoalHandlePickTag> & goal_handle, const std::string & stage)
{
    manip_task_execution::publishStage<PickTag>(get_logger(), "[ACTION]", goal_handle, stage);
}

bool PickActionServer::sleepInterruptibly(std::chrono::milliseconds duration)
{
    return manip_task_execution::sleepInterruptibly(
        duration, [this]() {return cancellationRequested();});
}

bool PickActionServer::cancellationRequested() const
{
    return cancel_requested_.load();
}

void PickActionServer::releaseExecutionResources()
{
    status_->active(false);
    status_->label("");
    // Auditoria 2026-08-07, item 2.6: NAO zerar active_arm_/gripper_ —
    // manter um MGI vivo preserva o CurrentStateMonitor COMPARTILHADO
    // aquecido (a subscription de joint_states nao esfria entre goals;
    // era a causa do "Failed to fetch current robot state" no 1o uso).
    cancel_requested_.store(false);
    execution_lock_->release();
}

rclcpp_action::GoalResponse PickActionServer::handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const PickTag::Goal> goal)
{
    if (goal->tag_frame.empty()) {
        RCLCPP_WARN(this->get_logger(), "Rejecting PICK goal: tag_frame is empty");
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!execution_lock_->tryAcquire()) {
        RCLCPP_WARN(
            this->get_logger(),
            "Rejecting PICK for '%s': manipulator is busy",
            goal->tag_frame.c_str());
        return rclcpp_action::GoalResponse::REJECT;
    }

    cancel_requested_.store(false);
    RCLCPP_INFO(
        this->get_logger(),
        "Received goal tag=%s table_pose=%s final_attempt=%s",
        goal->tag_frame.c_str(),
        goal->table_pose.empty() ? "<vazio>" : goal->table_pose.c_str(),
        goal->final_attempt ? "true" : "false");
    last_pick_failure_reason_.clear();
    // Fila de alcance (2026-08-28): estado por goal.
    last_failure_unreachable_ = false;
    last_suggested_shift_m_ = 0.0;
    last_unreachable_target_.reset();
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PickActionServer::handle_cancel(
    const std::shared_ptr<GoalHandlePickTag>)
{
    RCLCPP_WARN(this->get_logger(), "PICK cancellation requested");
    cancel_requested_.store(true);
    motion_->stop();
    return rclcpp_action::CancelResponse::ACCEPT;
}

void PickActionServer::handle_accepted(const std::shared_ptr<GoalHandlePickTag> goal_handle)
{
    std::thread(
        std::bind(
            &PickActionServer::execute,
            this,
            std::placeholders::_1),
        goal_handle).detach();
}

void PickActionServer::execute(const std::shared_ptr<GoalHandlePickTag> goal_handle)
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
    status_->label(
        "PEGANDO " + manip_task_execution::tagLabelName(goal->tag_frame) +
        (goal->table_pose.empty() ? std::string() : "  |  " + goal->table_pose));
    auto result = std::make_shared<PickTag::Result>();
    last_grasp_joints_.clear();

    // Fila de alcance (2026-08-28): os campos de alcance saem preenchidos
    // em TODOS os desfechos. unreachable so e verdadeiro sem sucesso —
    // o executor adia o objeto quando o ve, e um pick concluido nunca
    // pode ser adiado. target_x/y ficam como diagnostico sempre que a
    // escada custom chegou a montar um alvo.
    const auto fill_reach_fields = [this, &result](bool physical_success)
        {
            result->unreachable = !physical_success && last_failure_unreachable_;
            result->suggested_base_shift_m =
                result->unreachable ?
                static_cast<float>(last_suggested_shift_m_) : 0.0f;
            if (last_unreachable_target_) {
                result->target_x = static_cast<float>(last_unreachable_target_->x());
                result->target_y = static_cast<float>(last_unreachable_target_->y());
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
            result->fail_reason = last_pick_failure_reason_;
            fill_reach_fields(false);
            execution_guard.release();
            if (cancellationRequested() || goal_handle->is_canceling()) {
                result->message = "Pick cancelado: " + message;
                goal_handle->canceled(result);
            } else {
                result->message = message;
                goal_handle->abort(result);
            }
        };

    if (cancellationRequested() || goal_handle->is_canceling()) {
        finish_failure("canceled before execution started");
        return;
    }

    std::string container_pose;
    std::string lookup_error;
    if (!container_state_store_->findFirstEmptyContainer(&container_pose, &lookup_error)) {
        result->success = false;
        result->message =
            "Pick failed: could not resolve an empty container from yaml: " + lookup_error;
        finish_failure(result->message);
        return;
    }

    auto arm = createArmInterface();
    auto gripper = motion_->interfaceFor("gripper");
    if (!arm || !gripper) {
        finish_failure(
            "Pick failed: move_group indisponivel (MoveGroupInterface nao "
            "conectou em 15s) — stack de manipulacao no ar?");
        return;
    }
    motion_->setActive(arm, gripper);

    // Item 2.6b: warmup UNICO do monitor de estado no inicio do goal —
    // a 1a leitura paga a assinatura de joint_states; as demais sao quentes.
    if (!arm->getCurrentState(5.0)) {
        finish_failure(
            "Pick failed: sem joint_states em 5s (bringup da Pi no ar?)");
        return;
    }

    gripper->setMaxVelocityScalingFactor(1.0);
    gripper->setMaxAccelerationScalingFactor(1.0);

    // 2026-08-12: a prateleira parte de uma pose propria e roda a
    // sequencia de duas fases com a IK custom. Mesa comum = caminho
    // validado de sempre, sem nenhum desvio.
    const bool is_shelf = std::find(
        shelf_table_poses_.begin(), shelf_table_poses_.end(),
        goal->table_pose) != shelf_table_poses_.end();
    const std::string start_pose = is_shelf ? kShelfStartPose : "pegar_obj";
    RCLCPP_INFO(
        this->get_logger(),
        "PICK de %s: table_pose='%s' -> %s (pose de partida: %s)",
        goal->tag_frame.c_str(),
        goal->table_pose.empty() ? "<vazio>" : goal->table_pose.c_str(),
        is_shelf ? "PRATELEIRA" : "mesa comum",
        start_pose.c_str());

    // 2026-11-26 (operador): a garra abre NO CAMINHO para a pose de partida
    // (arm_with_gripper: pose + gripper_open). Sem o grupo, ou se falhar,
    // o caminho antigo: abre a garra e depois move.
    if (is_shelf) {
        publishStage(goal_handle, "shelf_recuando_base");
        recuarAntesDoPickShelf(arm);
    }
    publishStage(goal_handle, "going_pegar_obj");
    const bool junto = motion_->moveArmWithGripper(start_pose, start_pose + " initial");
    if (!junto) {
        publishStage(goal_handle, "opening_gripper");
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_open");
        if (!motion_->planAndExecute(gripper, "open gripper")) {
            finish_failure("Pick failed while opening gripper");
            return;
        }
        publishStage(goal_handle, "going_pegar_obj");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(start_pose);
    }
    gripper_wide_open_ = false;
    if (!junto && !motion_->planAndExecute(arm, start_pose + " initial")) {
        RCLCPP_WARN(
            this->get_logger(),
            "Initial %s move failed. Retrying from home to avoid residual state between sequential picks.",
            start_pose.c_str());

        arm->setStartStateToCurrentState();
        arm->setNamedTarget("home");
        if (!motion_->planAndExecute(arm, "home recovery before " + start_pose)) {
            finish_failure("Pick failed while recovering to home before " + start_pose);
            return;
        }

        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(start_pose);
        if (!motion_->planAndExecute(arm, start_pose + " initial after home recovery")) {
            finish_failure("Pick failed while moving to " + start_pose + " after home recovery");
            return;
        }
    }

    // 2026-08-29 (pedido do operador): chegou em pegar_obj -> garra na
    // pose LARGA (gripper_full_open) antes do ciclo. So' mesa comum: na
    // prateleira (pegar_obj_sh) os dedos abertos ao maximo esbarrariam
    // nas tabuas. Falha aqui NAO derruba o pick (a garra ja esta aberta
    // pelo gripper_open de antes do movimento).
    if (!is_shelf && !start_gripper_pose_.empty()) {
        publishStage(goal_handle, "gripper_full_open_at_pegar_obj");
        gripper->setStartStateToCurrentState();
        if (!gripper->setNamedTarget(start_gripper_pose_) ||
            !motion_->planAndExecute(gripper, start_gripper_pose_ + " em " + start_pose)) {
            RCLCPP_WARN(
                this->get_logger(),
                "Garra nao foi para '%s' em %s (pose existe no SRDF?) — sigo com a abertura normal.",
                start_gripper_pose_.c_str(), start_pose.c_str());
            gripper_wide_open_ = false;
        } else {
            gripper_wide_open_ = true;  // volta a gripper_open antes da descida
        }
    }

    // approach_task MTC removido (auditoria 2026-08-07, item 1.3) — o
    // braco ja esta em pegar_obj pelo bloco acima; segue direto ao ciclo.
    if (!sleepInterruptibly(std::chrono::milliseconds(200))) {
        finish_failure("canceled before the pick cycle");
        return;
    }

    const int max_pick_attempts =
        grasp_retry_attempts_ < 0 ? 1 : grasp_retry_attempts_ + 1;
    bool cycle_success = false;
    bool retryable_failure = false;
    bool object_still_grasped = false;
    int attempts_done = 0;

    // 2026-08-31 (pedido do operador): frame efetivo da pega — pode
    // trocar para a pose inicial gravada (fallback_frame) se a tag sumir.
    std::string frame_to_pick = goal->tag_frame;
    bool fallback_used = false;
    for (int attempt = 1; attempt <= max_pick_attempts; ++attempt) {
        attempts_done = attempt;
        const std::string cycle_name =
            max_pick_attempts == 1 ?
            "ACTION_CYCLE" :
            "ACTION_CYCLE_ATTEMPT_" + std::to_string(attempt);

        motion_->setActive(arm, gripper);

        cycle_success = runPickCycle(
            arm,
            gripper,
            frame_to_pick,
            container_pose,
            cycle_name,
            goal_handle,
            is_shelf,
            retryable_failure,
            object_still_grasped);

        if (cycle_success) {
            break;
        }

        if (object_still_grasped) {
            break;  // bloco na garra: nunca retentar/pular — abortar
        }

        if (cancellationRequested() || goal_handle->is_canceling()) {
            break;
        }

        // 2026-08-31 (pedido do operador): a tag da ponta some da camera
        // — com fallback_frame (pose INICIAL gravada, frame difundido
        // pelo no AMT1), as tentativas seguintes pegam por ele.
        bool trocou_para_reserva = false;
        if (!fallback_used && !goal->fallback_frame.empty() &&
            last_pick_failure_reason_ == "tag_nao_encontrada")
        {
            fallback_used = true;
            trocou_para_reserva = true;
            frame_to_pick = goal->fallback_frame;
            retryable_failure = true;
            RCLCPP_WARN(
                this->get_logger(),
                "PICK de %s: tag nao vista — usando a POSE INICIAL gravada (%s) nas proximas tentativas.",
                goal->tag_frame.c_str(), frame_to_pick.c_str());
        }

        if (!retryable_failure || attempt >= max_pick_attempts) {
            break;
        }

        // 2026-11-26 (operador: "quando esta procurando a tag e nao acha, ele
        // procura 3 vezes da mesma forma e depois se mexe. Nao precisa passar
        // por todas as iks antes de se mover"): sem tag, a tentativa seguinte
        // repetiria a MESMA busca (deteccao + j1 na ultima vista + varredura);
        // a escada de IK so' ajuda quem ja' viu a tag. Sai ja' (skipped,
        // tag_nao_encontrada) para quem chamou mover a base. A reserva
        // (fallback_frame) continua valendo: ela troca o alvo, nao repete.
        if (last_pick_failure_reason_ == "tag_nao_encontrada" && !trocou_para_reserva) {
            RCLCPP_WARN(
                this->get_logger(),
                "PICK de %s: tag nao encontrada na tentativa %d — nao repito a mesma busca; "
                "volto para a base se mexer.",
                frame_to_pick.c_str(), attempt);
            break;
        }

        if (attempt < max_pick_attempts) {
            publishStage(goal_handle, "preparing_next_pick_attempt");
            // Mesa: 1->2 repete a escada por cima com uma leitura NOVA
            // da tag (2026-08-28: nao ha mais pega frontal), sem mexer
            // nas tolerancias; a frase antiga so vale entrando no degrau
            // MoveIt (3+). Shelf mantem a frase historica.
        }

        publishStage(goal_handle, "retrying_grasp");
        RCLCPP_WARN(
            this->get_logger(),
            "Pick attempt %d/%d falhou (retentavel). Tentando de novo.",
            attempt,
            max_pick_attempts);

        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(start_pose);
        if (!motion_->planAndExecute(arm, "return " + start_pose + " before grasp retry")) {
            finish_failure("Pick failed while preparing grasp retry");
            return;
        }

        if (!sleepInterruptibly(std::chrono::milliseconds(100))) {
            finish_failure("canceled before grasp retry");
            return;
        }
    }

    // Item 2.2b (ANTES do cancel generico): bloco preso na garra e a
    // informacao mais importante do desfecho — NAO recolher (estado
    // fisico incerto), NAO pular: abortar com causa explicita para o
    // operador intervir. finish_failure ja resolve canceled vs abort.
    if (object_still_grasped) {
        finish_failure(
            "object_still_grasped: transporte falhou 2x com o bloco na "
            "garra — intervencao manual necessaria.");
        return;
    }

    const bool success = cycle_success;
    // Fila de alcance: saida cedo (alvo visto, sem IK, ainda nao e a
    // tentativa final) — vira skip com unreachable=true MESMO com
    // skip_failed_pick_after_retries=false, porque o executor vai
    // deslocar a base e pedir este pick de novo.
    // Nao e const: se o recolhimento do braco falhar (abaixo), a saida
    // cedo e rebaixada a skip/abort normal sem unreachable.
    bool unreachable_bailout =
        !success && last_failure_unreachable_ &&
        unreachable_bailout_enabled_ && !goal->final_attempt;

    // Verificacao adversarial 2026-08-10: gravar o container ANTES de
    // responder um cancel tardio — coleta concluida com cancel chegando
    // na saida deixava o yaml 'empty' e o proximo pick soltava um 2o
    // bloco no mesmo container.
    bool state_write_success = true;
    std::string state_write_error;
    if (success) {
        state_write_success = container_state_store_->setOccupied(
            container_pose,
            goal->tag_frame,
            &state_write_error);
        if (!state_write_success) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to update container state file %s: %s",
                container_state_file_.c_str(),
                state_write_error.c_str());
        }
    }

    if (cancellationRequested() || goal_handle->is_canceling()) {
        if (!success) {
            finish_failure("canceled during pick cycle");
            return;
        }
        result->success = true;
        result->message = "Pick completed (cancel recebido apos a coleta)";
        fill_reach_fields(true);
        execution_guard.release();
        goal_handle->canceled(result);
        return;
    }

    // Pedido do operador (2026-08-07): apos a falha FINAL, voltar o braco
    // para a pose de transporte (melhor esforco) — a missao nunca segue
    // com o braco em posicao imprevisivel — e anunciar o desfecho.
    // Fila de alcance: a saida cedo por "fora de alcance" tambem passa
    // por aqui — o braco DEVE estar de volta em pegar_obj quando o
    // executor deslocar a base e mandar este pick de novo.
    if (!cycle_success && arm) {
        RCLCPP_ERROR(
            this->get_logger(),
            "PICK de %s %s em %d tentativa(s). Recolhendo o braco "
            "para %s antes de seguir.",
            goal->tag_frame.c_str(),
            unreachable_bailout ? "saiu cedo (alvo fora de alcance)" : "FALHOU",
            attempts_done, start_pose.c_str());
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(start_pose);
        bool retracted = motion_->planAndExecute(arm, "recolher apos falha final do pick");

        // Revisao 2026-08-28: na saida cedo por alcance o executor vai
        // DESLOCAR A BASE logo em seguida - nunca com o braco estendido
        // sobre a mesa. Se o recolhimento direto falhar, tenta o mesmo
        // caminho de recuperacao via home usado no inicio do execute;
        // persistindo a falha, o goal deixa de ser "fora de alcance"
        // (vira skip/abort normal, sugestao 0) para a base ficar parada.
        if (!retracted && unreachable_bailout) {
            RCLCPP_WARN(
                this->get_logger(),
                "Recolhimento direto para %s falhou apos saida cedo por "
                "alcance. Tentando recuperar via home.",
                start_pose.c_str());
            arm->setStartStateToCurrentState();
            arm->setNamedTarget("home");
            if (motion_->planAndExecute(arm, "home recovery apos saida cedo por alcance")) {
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget(start_pose);
                retracted = motion_->planAndExecute(
                    arm, start_pose + " apos home recovery (saida cedo por alcance)");
            }
            if (!retracted) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "PICK de %s: braco NAO voltou a %s (nem via home) apos "
                    "saida cedo por alcance. A base NAO pode se mover com o "
                    "braco fora da pose de transporte - rebaixando para "
                    "skip/abort normal SEM unreachable (sugestao 0).",
                    goal->tag_frame.c_str(), start_pose.c_str());
                last_failure_unreachable_ = false;
                last_suggested_shift_m_ = 0.0;
                unreachable_bailout = false;
            }
        }
    }

    // Item 2.9: sucesso FISICO manda — falha de I/O do yaml vira WARN +
    // flag na mensagem, nunca aborta uma coleta ja realizada.
    result->success = success;
    if (success) {
        result->grasp_joints.assign(last_grasp_joints_.begin(), last_grasp_joints_.end());
    }
    fill_reach_fields(success);
    if (success && state_write_success) {
        result->message = "Pick completed";
    } else if (success && !state_write_success) {
        result->message =
            "Pick completed (AVISO: falha ao gravar container yaml: " +
            state_write_error + ")";
        RCLCPP_WARN(
            this->get_logger(),
            "Pick fisicamente OK mas o yaml de containers nao gravou: %s",
            state_write_error.c_str());
    } else {
        result->message = "Pick failed";
    }

    if (result->success) {
        publishStage(goal_handle, "done");
        execution_guard.release();
        goal_handle->succeed(result);
    } else if (unreachable_bailout) {
        // Fila de alcance: nao e falha — o executor desloca a base e
        // volta. success=true + skipped=true + unreachable=true.
        publishStage(goal_handle, "skipped_unreachable");
        result->success = true;
        result->skipped = true;
        result->fail_reason = last_pick_failure_reason_;
        char shift_txt[32];
        std::snprintf(
            shift_txt, sizeof(shift_txt), "%+.2f", last_suggested_shift_m_);
        result->message =
            "Pick pulado: alvo visto mas fora de alcance (sugestao base " +
            std::string(shift_txt) + " m)";
        execution_guard.release();
        goal_handle->succeed(result);
    } else if (!cycle_success && skip_failed_pick_after_retries_) {
        publishStage(goal_handle, "skipped_after_pick_retries");
        result->success = true;
        result->skipped = true;  // item 2.5: contrato explicito
        result->fail_reason = last_pick_failure_reason_;
        result->message = "Pick pulado apos esgotar as tentativas (" +
            last_pick_failure_reason_ + ")";
        execution_guard.release();
        goal_handle->succeed(result);
    } else {
        result->fail_reason = last_pick_failure_reason_;
        finish_failure(result->message);
    }
}
