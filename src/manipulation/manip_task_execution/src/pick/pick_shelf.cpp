// Pick na PRATELEIRA (MesaSh): re da base antes do pick (servico do
// dock_align_node), IK propria com a garra a 45 graus (kMiddle), entrada na
// prateleira e saida de volta sem raspar.
#include "pick_action_server.hpp"

/// Re da base antes do pick da shelf (servico do dock_align_node). Falha so'
/// avisa: o pick segue de onde a base esta', como antes.
void PickActionServer::recuarAntesDoPickShelf(const std::shared_ptr<MoveGroupInterface> & arm)
{
    if (!this->get_parameter("shelf_recuar_antes_do_pick").as_bool()) {
        return;
    }
    // So' com a ponta da garra recolhida: esticada para dentro da estante
    // (MesaSh, fases do pick: >= 0,35 m a frente) a re arrastaria o braco.
    // 2026-11-29: antes exigia home exato e pulava com o braco em pegar_obj_sh
    // (0,19 m a frente, fora da estante). home/pegar_obj*/containers/pirocao
    // ficam a <= 0,19 m.
    constexpr double kPontaMaxFrenteM = 0.25;
    const std::vector<double> cur = motion_->currentJoints(arm);
    if (cur.size() < 5) {
        RCLCPP_WARN(this->get_logger(), "[shelf] sem estado do braco - nao recuo a base; pego daqui.");
        return;
    }
    Eigen::Vector3d ponta;
    Eigen::Matrix3d rot;
    manip_task_execution::forwardKinematics(
        {cur[0], cur[1], cur[2], cur[3], cur[4]}, manip_task_execution::ArmModel{}, ponta, rot);
    if (ponta.y() > kPontaMaxFrenteM) {   // +y do frame do braco = frente do robo
        RCLCPP_WARN(this->get_logger(),
            "[shelf] ponta da garra %.2f m a frente (> %.2f) - nao recuo a base; pego daqui.",
            ponta.y(), kPontaMaxFrenteM);
        return;
    }
    if (!recuo_pick_shelf_client_->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_WARN(this->get_logger(), "[shelf] servico /recuar_para_pick_shelf fora do ar - pego daqui.");
        return;
    }
    auto fut = recuo_pick_shelf_client_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto inicio = std::chrono::steady_clock::now();
    while (fut.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (cancellationRequested() || !rclcpp::ok() ||
            std::chrono::steady_clock::now() - inicio > std::chrono::seconds(20))
        {
            RCLCPP_WARN(this->get_logger(), "[shelf] sem resposta do recuo antes do pick - pego daqui.");
            return;
        }
    }
    const auto res = fut.get();
    if (res->success) {
        RCLCPP_INFO(this->get_logger(), "[shelf] recuo antes do pick: %s", res->message.c_str());
    } else {
        RCLCPP_WARN(this->get_logger(), "[shelf] recuo antes do pick falhou (%s) - pego daqui.",
            res->message.c_str());
    }
}

/// Postura da fase 1 (entrada e saida da prateleira) para a estacao do goal.
std::array<double, 5> PickActionServer::shelfPhase1(
    double j1, const std::shared_ptr<GoalHandlePickTag> & goal_handle) const
{
    const std::string ws = goal_handle ? goal_handle->get_goal()->ws : std::string();
    const bool baixa = std::find(
        shelf_fase1_baixa_ws_.begin(), shelf_fase1_baixa_ws_.end(), ws) !=
        shelf_fase1_baixa_ws_.end();
    return {
        j1, baixa ? kShelfLowPhase1Joint2 : kShelfPhase1Joint2, kShelfPhase1Joint3,
        baixa ? kShelfLowPhase1Joint4 : kShelfPhase1Joint4, kShelfWristJoint5};
}

/// IK da shelf (45 graus, punho +1.5708). Primeiro a IK ESTRITA; sem solucao
/// e com shelf_j4_free (2026-08-24), resolve so' a POSICAO com a orientacao
/// como preferencia, limitada a shelf_free_max_dev_deg e j2 <= shelf_free_j2_max
/// (sem esses limites o solver dobrava o braco com a garra para cima).
bool PickActionServer::solveShelfIk(
    const std::string & tag_frame,
    const std::string & cycle_name,
    std::array<double, 5> & q_out)
{
    return solveShelfIkAt(
        tag_frame,
        manip_task_execution::tiltFromVertical(
            manip_task_execution::ToolDirection::kMiddle),
        "shelf", cycle_name, q_out);
}

/// IK da prateleira para uma inclinacao qualquer da ferramenta (rad a
/// partir da vertical): estrita primeiro; se nao alcancar e shelf_j4_free,
/// posicao exata com a orientacao livre (limitada). `label` so muda logs.
bool PickActionServer::solveShelfIkAt(
    const std::string & tag_frame,
    double tilt_from_vertical,
    const char * label,
    const std::string & cycle_name,
    std::array<double, 5> & q_out,
    double target_z_offset,
    bool * used_free_fallback)
{
    if (used_free_fallback) {
        *used_free_fallback = false;
    }
    manip_task_execution::ArmModel model;
    model.j3_max = std::min(model.j3_max, shelf_j3_max_);   // batente real (2026-11-18)
    const CustomIkOutcome strict = solveCustomIkForTag(
        tag_frame, tilt_from_vertical, kShelfWristJoint5, label, cycle_name, q_out,
        nullptr, manip_task_execution::IkOptions{}, model,
        target_z_offset);
    if (strict == CustomIkOutcome::kOk) {
        return true;
    }
    if (strict == CustomIkOutcome::kNoTransform || !shelf_j4_free_) {
        return false;
    }

    RCLCPP_WARN(
        this->get_logger(),
        "[%s] %s: %.0f graus inalcancavel (o ERRO acima e' da IK estrita) "
        "— tentando com a J4 livre (desvio ate %.0f graus, j2 <= %.2f).",
        cycle_name.c_str(), label, tilt_from_vertical * 180.0 / M_PI,
        shelf_free_max_dev_deg_, shelf_free_j2_max_);
    manip_task_execution::IkOptions options;
    options.orientation_weight = 0.0;  // posicao exata, orientacao livre
    options.max_orientation_error = shelf_free_max_dev_deg_ * M_PI / 180.0;
    model.j2_max = std::min(model.j2_max, shelf_free_j2_max_);
    const std::string free_label = std::string(label) + " (J4 livre)";
    const bool ok = solveCustomIkForTag(
        tag_frame, tilt_from_vertical, kShelfWristJoint5, free_label.c_str(),
        cycle_name, q_out, nullptr, options, model,
        target_z_offset) == CustomIkOutcome::kOk;
    if (ok && used_free_fallback) {
        *used_free_fallback = true;
    }
    return ok;
}

/// Sequencia de aproximacao da prateleira (fases 1 e 2).
bool PickActionServer::approachShelfTarget(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & tag_frame,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    std::array<double, 5> & q_ik_out)
{
    shelf_lift_q_.reset();  // estado da pre-pega e' por ciclo
    if (!solveShelfIk(tag_frame, cycle_name, q_ik_out)) {
        return false;
    }

    // A tag e' lida so' antes de mover (2026-08-15); depois, juntas exatas da
    // IK propria, e o "pegar o vazio" fica com a verificacao de esforco. A
    // PEGADA (fase 2) tem IK propria a shelf_grasp_tilt_deg da vertical
    // (2026-08-24); sem solucao, usa a de 45 graus da fase 1, com WARN.
    std::array<double, 5> q_grasp = q_ik_out;
    const double grasp_tilt = shelf_grasp_tilt_deg_ * M_PI / 180.0;
    const double tilt_45 = manip_task_execution::tiltFromVertical(
        manip_task_execution::ToolDirection::kMiddle);
    if (std::abs(grasp_tilt - tilt_45) > 1e-6) {
        std::array<double, 5> q_try{};
        bool grasp_used_free = false;
        if (solveShelfIkAt(
                tag_frame, grasp_tilt, "shelf pegada", cycle_name, q_try, 0.0,
                &grasp_used_free))
        {
            q_grasp = q_try;
            RCLCPP_INFO(
                this->get_logger(),
                "[%s] shelf: fase 2 com a ferramenta a %.0f graus da vertical "
                "(J4 %.3f -> %.3f em relacao a fase 1).",
                cycle_name.c_str(), shelf_grasp_tilt_deg_, q_ik_out[3], q_try[3]);

            // Pre-pega ACIMA do bloco (revisao 24/08): indo direto da fase
            // 1 para a pegada, a interpolacao em juntas faz o TCP chegar
            // de rasante (2,7-3,3 cm de deslizamento radial no ultimo cm
            // de descida) e, na retirada, arrasta o bloco no tampo antes
            // de descolar. Com o ponto shelf_bottom_pre_lift_m acima, a
            // descida (2b) e a subida do retorno viram quase verticais.
            if (shelf_bottom_pre_lift_m_ > 0.0) {
                std::array<double, 5> q_lift{};
                bool lift_used_free = false;
                if (solveShelfIkAt(
                        tag_frame, grasp_tilt, "shelf pre-pega", cycle_name,
                        q_lift, shelf_bottom_pre_lift_m_, &lift_used_free))
                {
                    if (lift_used_free && !grasp_used_free) {
                        // Pegada estrita mas pre-pega so com a orientacao
                        // livre: ferramentas em angulos diferentes, a
                        // descida 2a->2 nao seria vertical. Melhor sem.
                        RCLCPP_WARN(
                            this->get_logger(),
                            "[%s] shelf: pre-pega so resolve com a J4 livre e a "
                            "pegada e' estrita — orientacoes diferentes; fase 2 "
                            "direto na pegada.",
                            cycle_name.c_str());
                    } else {
                        shelf_lift_q_ = q_lift;
                    }
                } else {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "[%s] shelf: pre-pega %.0f mm acima sem solucao — fase 2 "
                        "direto na pegada.",
                        cycle_name.c_str(), shelf_bottom_pre_lift_m_ * 1000.0);
                }
            }
        } else {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] shelf: pegada a %.0f graus sem solucao — fase 2 com a "
                "solucao de 45 graus.",
                cycle_name.c_str(), shelf_grasp_tilt_deg_);
        }
    }

    publishStage(goal_handle, "shelf_phase1");
    const std::array<double, 5> phase1 = shelfPhase1(q_ik_out[0], goal_handle);
    RCLCPP_INFO(
        this->get_logger(), "[%s] shelf fase 1 (ws '%s'): j2 %.0f, j3 %.0f, j4 %.0f graus.",
        cycle_name.c_str(), goal_handle->get_goal()->ws.c_str(), phase1[1] * 180.0 / M_PI,
        phase1[2] * 180.0 / M_PI, phase1[3] * 180.0 / M_PI);
    if (!motion_->moveToJoints(arm, phase1, cycle_name + " shelf fase1")) {
        return false;
    }

    // Depois da fase 1 o braco esta na boca do vao: qualquer falha daqui
    // para frente sai pelo caminho inverso antes de devolver false —
    // senao o retry planeja de dentro da estante direto para pegar_obj_sh
    // e arrasta o braco pela prateleira.
    const auto fail_and_leave = [&]() {
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] shelf: falha na aproximacao — saindo da estante pelo caminho "
            "inverso antes de desistir.",
            cycle_name.c_str());
        (void)retreatFromShelf(arm, q_ik_out, cycle_name, goal_handle);
        return false;
    };

    if (shelf_lift_q_) {
        publishStage(goal_handle, "shelf_phase2_pre_grasp");
        const std::array<double, 5> phase2a{
            (*shelf_lift_q_)[0], (*shelf_lift_q_)[1], (*shelf_lift_q_)[2],
            (*shelf_lift_q_)[3], kShelfWristJoint5};
        if (!motion_->moveToJoints(arm, phase2a, cycle_name + " shelf fase2a (pre-pega)")) {
            return fail_and_leave();
        }
    }

    publishStage(goal_handle, "shelf_phase2");
    const std::array<double, 5> phase2{
        q_grasp[0], q_grasp[1], q_grasp[2], q_grasp[3], kShelfWristJoint5};
    if (!motion_->moveToJoints(arm, phase2, cycle_name + " shelf fase2")) {
        return fail_and_leave();
    }

    // FASE 3 (pedido do operador 2026-08-24): J3 e J4 giram os deltas
    // shelf_phase3_j3/j4_delta_deg num unico movimento, independente da
    // pose do bloco; em seguida o chamador fecha a garra. O retorno
    // continua partindo daqui direto para a postura da fase 1.
    if (std::abs(shelf_phase3_j4_delta_deg_) > 1e-9 ||
        std::abs(shelf_phase3_j3_delta_deg_) > 1e-9)
    {
        publishStage(goal_handle, "shelf_phase3");
        std::array<double, 5> phase3 = phase2;
        const manip_task_execution::ArmModel limits;
        phase3[2] = std::max(
            limits.j3_min,
            std::min(
                std::min(limits.j3_max, shelf_j3_max_),
                phase2[2] + shelf_phase3_j3_delta_deg_ * M_PI / 180.0));
        phase3[3] = std::max(
            limits.j4_min,
            std::min(limits.j4_max, phase2[3] + shelf_phase3_j4_delta_deg_ * M_PI / 180.0));
        RCLCPP_INFO(
            this->get_logger(),
            "[%s] shelf fase 3: J3 %.4f -> %.4f (%+.1f graus), J4 %.4f -> %.4f (%+.1f graus).",
            cycle_name.c_str(), phase2[2], phase3[2],
            (phase3[2] - phase2[2]) * 180.0 / M_PI, phase2[3], phase3[3],
            (phase3[3] - phase2[3]) * 180.0 / M_PI);
        if (!motion_->moveToJoints(arm, phase3, cycle_name + " shelf fase3 (j3/j4)")) {
            return fail_and_leave();
        }
    }
    return true;
}

/// Caminho inverso: desfaz a fase 2, depois a fase 1, e volta a pose de
/// partida da prateleira (pegar_obj_sh), com ou sem bloco.
bool PickActionServer::retreatFromShelf(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::array<double, 5> & q_ik,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle)
{
    publishStage(goal_handle, "shelf_retreat");

    // Pegada "bottom" com pre-pega: sobe na vertical primeiro (descola o
    // bloco do tampo) e so entao volta a postura da fase 1.
    if (shelf_lift_q_) {
        const std::array<double, 5> lift{
            (*shelf_lift_q_)[0], (*shelf_lift_q_)[1], (*shelf_lift_q_)[2],
            (*shelf_lift_q_)[3], kShelfWristJoint5};
        if (!motion_->moveToJoints(arm, lift, cycle_name + " shelf retorno subida")) {
            return false;
        }
    }

    const std::array<double, 5> phase1 = shelfPhase1(q_ik[0], goal_handle);
    if (!motion_->moveToJoints(arm, phase1, cycle_name + " shelf retorno fase1")) {
        return false;
    }
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget(kShelfStartPose);
    return motion_->planAndExecute(arm, cycle_name + " shelf retorno " + kShelfStartPose);
}
