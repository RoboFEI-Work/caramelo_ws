// Pick na MESA: IK propria a partir da tag (escada de inclinacoes), descida,
// conferencia de onde a ponta parou pela FK, subida depois de pegar e o
// tratamento de "tag vista mas fora de alcance" (unreachable + sugestao de
// deslocamento lateral da base).
#include "pick_action_server.hpp"

// Confere ONDE a ponta realmente parou depois de executar (2026-08-12): sem
// isto o ciclo fecha a garra em qualquer lugar que o braco tenha alcancado.
// `note` so enriquece a mensagem de erro.
bool PickActionServer::verifyTcpArrival(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & eef_link,
    const geometry_msgs::msg::Point & target_position,
    const std::string & label,
    const std::string & note)
{
    if (max_pose_error_m_ <= 0.0) {
        return true;
    }

    geometry_msgs::msg::PoseStamped achieved;
    try {
        achieved = arm->getCurrentPose(eef_link);
    } catch (const std::exception & ex) {
        RCLCPP_WARN_STREAM(
            this->get_logger(),
            "Nao consegui ler a pose atingida em " << label << " ("
                << ex.what() << ") — seguindo sem verificar.");
        return true;
    }

    const double dx = achieved.pose.position.x - target_position.x;
    const double dy = achieved.pose.position.y - target_position.y;
    const double dz = achieved.pose.position.z - target_position.z;
    const double err = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (err > max_pose_error_m_) {
        RCLCPP_ERROR(
            this->get_logger(),
            "[%s] o braco PAROU A %.1f cm do alvo (limite %.1f cm)%s. "
            "Alvo [%.3f %.3f %.3f], atingido [%.3f %.3f %.3f]. "
            "Falhando em vez de fechar a garra no vazio.",
            label.c_str(), err * 100.0, max_pose_error_m_ * 100.0,
            note.c_str(),
            target_position.x, target_position.y, target_position.z,
            achieved.pose.position.x, achieved.pose.position.y,
            achieved.pose.position.z);
        return false;
    }

    RCLCPP_INFO(
        this->get_logger(),
        "[%s] chegou a %.1f cm do alvo%s.",
        label.c_str(), err * 100.0, note.c_str());
    return true;
}

/// Resolve uma tag pela IK propria (generico: shelf E mesa). `q_out` sai
/// em ordem j1..j5. O alvo e convertido para o frame da BASE DO BRACO —
/// nao basta subtrair o X do mount: ha tambem um yaw de -1.57
/// (manip_mount_rpy). `label` so muda os logs ("shelf"/"mesa").
/// `target_yaw_out` (opcional): yaw do eixo X do frame alvo projetado no
/// plano XY da base do braco — usado para alinhar o j5 aos dedos.
/// `tilt_from_vertical`: direcao da ferramenta como inclinacao continua a
/// partir da vertical (0 = por cima, pi/4 = kMiddle, pi/2 = frente).
/// `target_out` (opcional, 2026-08-28): alvo montado no frame da base do
/// braco — preenchido assim que a TF chega, mesmo quando a IK nao acha
/// solucao (a fila de alcance precisa do alvo para sugerir o deslocamento
/// da base). Fica intocado em kNoTransform.
auto PickActionServer::solveCustomIkForTag(
    const std::string & tag_frame,
    double tilt_from_vertical,
    double q5_fixed,
    const char * label,
    const std::string & cycle_name,
    std::array<double, 5> & q_out,
    double * target_yaw_out,
    const manip_task_execution::IkOptions & ik_options,
    const manip_task_execution::ArmModel & arm_model,
    double target_z_offset,
    Eigen::Vector3d * target_out) -> CustomIkOutcome
{
    geometry_msgs::msg::TransformStamped tf_arm;
    try {
        tf_arm = tags_->tfBuffer()->lookupTransform(
            shelf_ik_reference_frame_, tag_frame,
            tf2::TimePointZero, tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & ex) {
        RCLCPP_ERROR(
            this->get_logger(),
            "[%s] %s: sem TF %s <- %s (%s)",
            cycle_name.c_str(), label, shelf_ik_reference_frame_.c_str(),
            tag_frame.c_str(), ex.what());
        return CustomIkOutcome::kNoTransform;
    }

    const Eigen::Vector3d target(
        tf_arm.transform.translation.x,
        tf_arm.transform.translation.y,
        tf_arm.transform.translation.z + target_z_offset);
    if (target_out) {
        *target_out = target;
    }

    if (!manip_task_execution::solveIk(
            target,
            tilt_from_vertical,
            q5_fixed,
            q_out,
            arm_model,
            ik_options))
    {
        RCLCPP_ERROR(
            this->get_logger(),
            "[%s] %s: IK propria nao achou solucao para [%.3f %.3f %.3f] "
            "em %s (ferramenta a %.0f graus da vertical).",
            cycle_name.c_str(), label, target.x(), target.y(), target.z(),
            shelf_ik_reference_frame_.c_str(),
            tilt_from_vertical * 180.0 / M_PI);
        return CustomIkOutcome::kNoSolution;
    }

    if (target_yaw_out) {
        *target_yaw_out = manip_task_execution::projectedFrameYaw(
            Eigen::Quaterniond(
                tf_arm.transform.rotation.w,
                tf_arm.transform.rotation.x,
                tf_arm.transform.rotation.y,
                tf_arm.transform.rotation.z).toRotationMatrix());
    }

    // Inclinacao REAL da ferramenta na solucao (com a orientacao livre,
    // ver shelf_j4_free, ela pode diferir da pedida).
    Eigen::Vector3d fk_position;
    Eigen::Matrix3d fk_rotation;
    manip_task_execution::forwardKinematics(
        q_out, manip_task_execution::ArmModel{}, fk_position, fk_rotation);
    const double achieved_tilt = std::acos(
        std::max(-1.0, std::min(1.0, -fk_rotation.col(2).z())));

    RCLCPP_INFO(
        this->get_logger(),
        "[%s] %s IK: alvo [%.3f %.3f %.3f] -> j "
        "[%.4f %.4f %.4f %.4f %.4f] (ferramenta a %.0f graus da vertical, "
        "pedido %.0f)",
        cycle_name.c_str(), label, target.x(), target.y(), target.z(),
        q_out[0], q_out[1], q_out[2], q_out[3], q_out[4],
        achieved_tilt * 180.0 / M_PI, tilt_from_vertical * 180.0 / M_PI);
    return CustomIkOutcome::kOk;
}

auto PickActionServer::approachTableTargetCustomIk(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & tag_frame,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle) -> TableApproachResult
{
    publishStage(goal_handle, "final_approach_custom_down");
    last_table_grasp_target_.reset();

    // 2026-11-17 (run_20261117_174849: nenhum pick, braco mandado 20 cm
    // ABAIXO do tampo): com o PC saturado (video da corrida anterior
    // renderizando, 1023% de 1200% de CPU) a tag "pulava" entre leituras
    // seguidas: z -0,03 -> -0,25 -> -0,27 -> -0,16 m, e o codigo seguia a
    // ultima. O bloco nao anda: leitura que discorda da anterior alem do
    // normal e' leitura ruim -> a tentativa falha como "tag perdida"
    // (retentavel) em vez de descer num ponto errado. Limites pelas
    // corridas gravadas: longe x perto ate' 7,2 cm (limite 12); perto x
    // perto, 50 releituras, ate' 4,6 cm (limite 7); o salto ruim foi de 11 a 22.
    const auto leitura_coerente = [&](
        const Eigen::Vector3d & antes, const Eigen::Vector3d & agora, const double limite_m,
        const char * quando) {
            const Eigen::Vector3d d = agora - antes;
            if (std::abs(d.z()) <= limite_m && std::hypot(d.x(), d.y()) <= limite_m) {
                return true;
            }
            RCLCPP_ERROR(
                this->get_logger(),
                "[%s] leitura da %s INCOERENTE (%s): alvo pulou dx=%+.1f dy=%+.1f dz=%+.1f cm "
                "(limite %.0f cm) - nao deso; tentativa falha como tag perdida.",
                cycle_name.c_str(), tag_frame.c_str(), quando, d.x() * 100.0, d.y() * 100.0,
                d.z() * 100.0, limite_m * 100.0);
            return false;
        };
    std::optional<Eigen::Vector3d> alvo_de_longe;

    // Fase 0 (2026-08-31, pedido do operador): IK com o TCP2 como
    // ferramenta (tcp_z = pick_pre_ik_tcp2_z) — a garra para ~13 cm antes
    // do alvo, a camera re-detecta a tag de perto e a escada normal (tcp)
    // parte de uma TF fresca. Sem solucao/movimento: WARN e segue.
    if (pre_ik_tcp2_ && pre_ik_tcp2_z_ > 0.0) {
        manip_task_execution::ArmModel tcp2_model{};
        tcp2_model.tcp_z = pre_ik_tcp2_z_;
        std::array<double, 5> q_pre{};
        double yaw_pre = 0.0;
        CustomIkOutcome out_pre =
            CustomIkOutcome::kNoSolution;
        double tilt_pre = 0.0;
        for (const double tilt : tableDownTiltsRad()) {
            Eigen::Vector3d alvo;
            out_pre = solveCustomIkForTag(
                tag_frame, tilt, 0.0, "pre_tcp2", cycle_name, q_pre, &yaw_pre,
                manip_task_execution::IkOptions{}, tcp2_model, 0.0, &alvo);
            if (out_pre == CustomIkOutcome::kNoTransform) {
                break;
            }
            alvo_de_longe = alvo;
            if (out_pre == CustomIkOutcome::kOk) {
                tilt_pre = tilt;
                break;
            }
        }
        if (out_pre == CustomIkOutcome::kOk) {
            q_pre[4] = manip_task_execution::computeWristForCubeYaw(yaw_pre, q_pre[0], tilt_pre);
            publishStage(goal_handle, "pre_ik_tcp2");
            RCLCPP_INFO(
                this->get_logger(),
                "[%s] pre-ponto TCP2 (tcp_z %.2f, %.0f graus): garra ~%.0f mm antes do alvo para re-detectar.",
                cycle_name.c_str(), pre_ik_tcp2_z_, tilt_pre * 180.0 / M_PI,
                (pre_ik_tcp2_z_ - manip_task_execution::ArmModel{}.tcp_z) * 1000.0);
            if (!motion_->moveJointsFirst(arm, q_pre, {0}, cycle_name + " pre_tcp2")) {
                RCLCPP_WARN(
                    this->get_logger(), "[%s] pre-ponto TCP2: movimento falhou — sigo para a aproximacao normal.",
                    cycle_name.c_str());
            } else {
                publishStage(goal_handle, "re_detecting_at_tcp2");
                if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, recompute_ik_settle_ms_)))) {
                    return TableApproachResult::kMoveFailed;
                }
                geometry_msgs::msg::TransformStamped fresh;
                if (!tags_->waitFresh(
                        shelf_ik_reference_frame_, tag_frame, fresh,
                        std::chrono::milliseconds(1500), std::chrono::milliseconds(100),
                        cycle_name + " re_detect_tcp2"))
                {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "[%s] pre-ponto TCP2: sem TF fresca da %s — a escada usa a ultima vista.",
                        cycle_name.c_str(), tag_frame.c_str());
                }
            }
        } else {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] pre-ponto TCP2 sem solucao de IK — sigo para a aproximacao normal.",
                cycle_name.c_str());
        }
    }

    std::array<double, 5> q{};
    double tag_yaw = 0.0;
    double tilt_used = 0.0;
    CustomIkOutcome outcome = CustomIkOutcome::kNoSolution;
    std::optional<Eigen::Vector3d> target_seen;

    // Escada "por cima": vertical estrita e depois inclinacoes
    // crescentes (table_down_tilt_ladder_deg). Nao ha mais degrau
    // frontal: se NENHUMA alcancar, o alvo esta "fora de alcance".
    auto solve_ladder = [&](std::array<double, 5> & q_out, double & yaw_out,
                            double & tilt_out, std::optional<Eigen::Vector3d> & seen_out) {
        CustomIkOutcome out = CustomIkOutcome::kNoSolution;
        for (const double tilt : tableDownTiltsRad()) {
            Eigen::Vector3d target;
            out = solveCustomIkForTag(
                tag_frame, tilt, 0.0, "mesa", cycle_name, q_out, &yaw_out,
                manip_task_execution::IkOptions{},
                manip_task_execution::ArmModel{}, 0.0, &target);
            if (out == CustomIkOutcome::kNoTransform) {
                break;
            }
            seen_out = target;
            if (out == CustomIkOutcome::kOk) {
                tilt_out = tilt;
                break;
            }
        }
        return out;
    };
    outcome = solve_ladder(q, tag_yaw, tilt_used, target_seen);

    if (outcome == CustomIkOutcome::kNoTransform) {
        return TableApproachResult::kNoTransform;
    }
    if (alvo_de_longe && target_seen &&
        !leitura_coerente(*alvo_de_longe, *target_seen, 0.12, "de longe x de perto"))
    {
        return TableApproachResult::kNoTransform;
    }
    if (outcome == CustomIkOutcome::kNoSolution) {
        // Quem decide (sair cedo x escada completa) e' o chamador
        // (handleTableUnreachable).
        last_unreachable_target_ = target_seen;
        return TableApproachResult::kUnreachable;
    }

    // O TCP fica no eixo do joint5: trocar q5 pos-solve nao move a
    // ponta, so gira a linha dos dedos para o yaw da tag (formula
    // generalizada para a ferramenta inclinada).
    q[4] = manip_task_execution::computeWristForCubeYaw(tag_yaw, q[0], tilt_used);
    RCLCPP_INFO(
        this->get_logger(),
        "[%s] mesa: pegada por cima a %.0f graus da vertical; j5 pela "
        "orientacao da tag: yaw=%.4f -> q5=%.4f",
        cycle_name.c_str(), tilt_used * 180.0 / M_PI, tag_yaw, q[4]);

    // Fase 1: SO a j1 (pedido do operador 2026-08-28): a base do braco
    // gira ate o azimute da tag com o resto parado.
    std::vector<double> cur;
    if (arm->getCurrentState(2.0)) {
        cur = arm->getCurrentJointValues();
    }
    if (cur.size() >= 5) {
        std::array<double, 5> first{cur[0], cur[1], cur[2], cur[3], cur[4]};
        first[0] = q[0];
        if (std::abs(first[0] - cur[0]) > 1e-3 &&
            !motion_->moveToJoints(arm, first, cycle_name + " mesa custom down [so j1]"))
        {
            return TableApproachResult::kMoveFailed;
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "[%s] sem estado atual - aproximacao em movimento unico.", cycle_name.c_str());
    }

    // Re-deteccao UMA vez (pedido do operador 2026-08-29): com a camera
    // ja apontada para a tag, le uma TF FRESCA e recalcula a IK. De
    // longe a camera erra o ponto; de perto acerta. Sem TF fresca,
    // segue com a primeira solucao (WARN). Se de perto nao houver IK, o
    // alvo esta mesmo fora de alcance.
    if (recompute_ik_after_j1_ && cur.size() >= 5) {
        publishStage(goal_handle, "re_detecting_after_j1");
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, recompute_ik_settle_ms_)))) {
            return TableApproachResult::kMoveFailed;
        }
        geometry_msgs::msg::TransformStamped fresh;
        if (!tags_->waitFresh(
                shelf_ik_reference_frame_, tag_frame, fresh,
                std::chrono::milliseconds(1500), std::chrono::milliseconds(100),
                cycle_name + " re_detect_after_j1"))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] re-deteccao apos a j1: sem TF fresca da %s - mantenho a primeira IK.",
                cycle_name.c_str(), tag_frame.c_str());
        } else {
            std::array<double, 5> q2{};
            double yaw2 = 0.0;
            double tilt2 = 0.0;
            std::optional<Eigen::Vector3d> seen2;
            const CustomIkOutcome out2 = solve_ladder(q2, yaw2, tilt2, seen2);
            if (seen2 && target_seen &&
                !leitura_coerente(*target_seen, *seen2, 0.07, "depois de girar a j1"))
            {
                return TableApproachResult::kNoTransform;
            }
            if (out2 == CustomIkOutcome::kOk) {
                Eigen::Vector3d d = Eigen::Vector3d::Zero();
                if (seen2 && target_seen) {
                    d = *seen2 - *target_seen;
                }
                q2[4] = manip_task_execution::computeWristForCubeYaw(yaw2, q2[0], tilt2);
                RCLCPP_INFO(
                    this->get_logger(),
                    "[%s] IK recalculada apos a j1: alvo moveu dx=%+.1f dy=%+.1f dz=%+.1f cm "
                    "(inclinacao %.0f -> %.0f graus, j1 %+.3f rad)",
                    cycle_name.c_str(), d.x() * 100.0, d.y() * 100.0, d.z() * 100.0,
                    tilt_used * 180.0 / M_PI, tilt2 * 180.0 / M_PI, q2[0] - q[0]);
                q = q2;
                tag_yaw = yaw2;
                tilt_used = tilt2;
                target_seen = seen2;
            } else if (out2 == CustomIkOutcome::kNoSolution) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[%s] re-deteccao apos a j1: de perto a IK NAO resolve - alvo fora de alcance.",
                    cycle_name.c_str());
                last_unreachable_target_ = seen2 ? seen2 : target_seen;
                return TableApproachResult::kUnreachable;
            } else {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[%s] re-deteccao apos a j1: TF da %s sumiu - mantenho a primeira IK.",
                    cycle_name.c_str(), tag_frame.c_str());
            }
        }
    }

    // 2026-08-29 (pedido do operador): full_open serve so' para ENXERGAR
    // as tags (dedos fora da imagem). Antes de descer a garra volta a
    // gripper_open, a pose normal da pega (dedos largos bateriam nos
    // cubos vizinhos). So' quando ainda esta na pose larga.
    if (gripper_wide_open_ && gripper) {
        publishStage(goal_handle, "gripper_open_before_descent");
        gripper->setStartStateToCurrentState();
        if (!gripper->setNamedTarget("gripper_open") ||
            !motion_->planAndExecute(gripper, cycle_name + " gripper_open antes da descida"))
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "[%s] garra nao voltou a gripper_open antes da descida - nao desco de garra larga.",
                cycle_name.c_str());
            return TableApproachResult::kMoveFailed;
        }
        gripper_wide_open_ = false;
    }

    // Fase 2: o resto das juntas (j1 pode ajustar um pouco se a IK mudou).
    if (!motion_->moveToJoints(arm, q, cycle_name + " mesa custom down [resto]")) {
        return TableApproachResult::kMoveFailed;
    }
    last_table_grasp_target_ = target_seen;
    last_table_grasp_tilt_ = tilt_used;
    last_table_grasp_q_ = q;
    return TableApproachResult::kOk;
}

/// Pedido do operador 2026-08-29: com o bloco preso, SUBIR na vertical
/// (mesmo x,y da pega; so z + pick_lift_after_grasp_m) ANTES de recolher
/// para pegar_obj — a interpolacao em juntas do retorno arrastava o bloco
/// pelo tampo e esbarrava nos vizinhos. IK custom com a MESMA inclinacao
/// e o mesmo punho da pega (j1 nao muda: mesmo x,y). Sem solucao na
/// altura pedida tenta a metade; sem nada, segue como antes (WARN).
bool PickActionServer::liftAfterGraspTable(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle)
{
    if (lift_after_grasp_m_ <= 0.0 || !last_table_grasp_target_) {
        return true;
    }
    publishStage(goal_handle, "lifting_after_grasp");
    for (const double lift : {lift_after_grasp_m_, lift_after_grasp_m_ * 0.5}) {
        Eigen::Vector3d target = *last_table_grasp_target_;
        target.z() += lift;
        std::array<double, 5> q_lift{};
        if (!manip_task_execution::solveIk(
                target, last_table_grasp_tilt_, 0.0, q_lift,
                manip_task_execution::ArmModel{}, manip_task_execution::IkOptions{}))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] subida pos-pega: sem IK a %.0f mm acima de [%.3f %.3f %.3f] (%.0f graus).",
                cycle_name.c_str(), lift * 1000.0, target.x(), target.y(), target.z(),
                last_table_grasp_tilt_ * 180.0 / M_PI);
            continue;
        }
        // Mesmo x,y => mesmo j1 (guarda contra ramo diferente da IK) e o
        // punho da pega (yaw da tag).
        if (std::abs(q_lift[0] - last_table_grasp_q_[0]) > 0.02) {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] subida pos-pega: IK mudou a j1 (%.3f -> %.3f rad); mantenho a da pega.",
                cycle_name.c_str(), last_table_grasp_q_[0], q_lift[0]);
            q_lift[0] = last_table_grasp_q_[0];
        }
        q_lift[4] = last_table_grasp_q_[4];
        RCLCPP_INFO(
            this->get_logger(),
            "[%s] subida pos-pega: %.0f mm na vertical (mesmo x,y) antes de recolher.",
            cycle_name.c_str(), lift * 1000.0);
        if (motion_->moveToJoints(arm, q_lift, cycle_name + " lift after grasp")) {
            return true;
        }
        RCLCPP_WARN(
            this->get_logger(), "[%s] subida pos-pega: movimento falhou — recolho como antes.",
            cycle_name.c_str());
        return false;
    }
    RCLCPP_WARN(
        this->get_logger(), "[%s] subida pos-pega: sem IK em nenhuma altura — recolho como antes.",
        cycle_name.c_str());
    return false;
}

/// Fila de alcance (2026-08-28): a escada custom VIU o alvo e nenhuma
/// inclinacao teve IK. Com o bailout ligado e o goal ainda nao sendo a
/// tentativa final da estacao, o pick sai cedo: pergunta a reach_shift
/// quantos cm de lado a base precisa andar (verificado pela mesma IK e
/// pela mesma escada) e devolve isso ao executor, SEM tentativas 2/3 nem
/// varredura. Na tentativa final (ou com o bailout desligado) o
/// comportamento e o de sempre: retentavel, escada completa, e os campos
/// de alcance ficam so como diagnostico no result.
void PickActionServer::handleTableUnreachable(
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    bool & retryable_failure)
{
    const bool final_attempt = goal_handle->get_goal()->final_attempt;
    const bool bailout = unreachable_bailout_enabled_ && !final_attempt;

    if (!last_unreachable_target_) {
        // Nao deveria acontecer (kUnreachable sempre guarda o alvo);
        // trata como a falha de IK de antes.
        retryable_failure = true;
        last_pick_failure_reason_ = "ik_custom_ou_execucao_falhou";
        return;
    }
    const Eigen::Vector3d target = *last_unreachable_target_;

    if (!bailout) {
        // Escada completa como antes; o alvo fica guardado para o result.
        // Revisao 2026-08-28: unreachable=true no result so como
        // diagnostico da passada FINAL da estacao. Com o parametro
        // desligado o skip normal sai com unreachable=false (igual ao
        // place), senao o executor veria um "fora de alcance" que o
        // servidor nunca tratou como tal.
        last_failure_unreachable_ = final_attempt;
        retryable_failure = true;
        last_pick_failure_reason_ = "ik_custom_ou_execucao_falhou";
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] mesa: alvo VISTO em [%.3f %.3f %.3f] (%s) sem IK em "
            "nenhuma inclinacao; %s — seguindo a escada completa.",
            cycle_name.c_str(), target.x(), target.y(), target.z(),
            shelf_ik_reference_frame_.c_str(),
            final_attempt ? "tentativa FINAL da estacao" :
            "unreachable_bailout_enabled=false");
        return;
    }

    publishStage(goal_handle, "unreachable_check");
    manip_task_execution::ReachShiftOptions opts;
    opts.candidates_m = unreachable_shift_candidates_m_;
    opts.tilts_rad = tableDownTiltsRad();
    opts.q5_fixed = 0.0;
    opts.lift_m = 0.0;
    opts.undershoot_margin_m = unreachable_shift_margin_m_;
    const manip_task_execution::ReachShiftResult shift =
        manip_task_execution::findBaseShiftForReach(target, opts);

    if (shift.reachable_now) {
        // Contradicao (a mesma IK, com a mesma escada, resolveu o alvo
        // sem mover a base): so pode ser leitura de TF diferente entre
        // as inclinacoes. Nao adia o objeto — retenta como antes, a
        // tentativa 2 le a tag de novo.
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] mesa: reach_shift resolve o alvo [%.3f %.3f %.3f] SEM "
            "mover a base, mas a escada da aproximacao nao achou IK "
            "(TF instavel?). Tratando como falha retentavel.",
            cycle_name.c_str(), target.x(), target.y(), target.z());
        retryable_failure = true;
        last_pick_failure_reason_ = "ik_custom_ou_execucao_falhou";
        return;
    }

    last_failure_unreachable_ = true;
    last_suggested_shift_m_ = shift.shift_m;
    last_pick_failure_reason_ = "alvo_fora_de_alcance";
    retryable_failure = false;  // sem tentativas 2/3 nem varredura

    RCLCPP_WARN(
        this->get_logger(),
        "[%s] mesa: alvo VISTO em [%.3f %.3f %.3f] (%s) FORA DO ALCANCE "
        "da escada por cima. Sugestao de deslocamento da base: %+.2f m "
        "(%s; alvo deslocado [%.3f %.3f %.3f], inclinacao %.0f graus). "
        "Saindo cedo: sem tentativas extras nem varredura (fila de "
        "alcance).",
        cycle_name.c_str(), target.x(), target.y(), target.z(),
        shelf_ik_reference_frame_.c_str(), shift.shift_m,
        shift.shift_m == 0.0 ? "de lado nao resolve" :
        (shift.shift_m > 0.0 ? "esquerda" : "direita"),
        shift.shifted_target.x(), shift.shifted_target.y(),
        shift.shifted_target.z(), shift.tilt_rad * 180.0 / M_PI);
}
