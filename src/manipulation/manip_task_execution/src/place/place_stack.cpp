// EMPILHAMENTO (stack_on): le a base da pilha pela mediana (ou pela
// memoria), calcula a altura do proximo nivel e solta o cubo em cima.
#include "place_action_server.hpp"

/// Le a base da pilha pela MEDIANA e, se nao juntar leituras suficientes
/// (ou a dispersao reprovar), cai para UMA leitura — degradado, mas ainda
/// respeitando idade e `not_before`, para nunca voltar a usar a medida
/// tirada de longe. `stack_tag_samples` <= 1 desliga a mediana.
bool PlaceActionServer::stackReadBase(
    const std::string & base_frame,
    geometry_msgs::msg::TransformStamped & out_tf,
    const std::optional<rclcpp::Time> & not_before,
    const std::string & cycle_name,
    const std::chrono::milliseconds timeout)
{
    if (stack_tag_samples_ > 1) {
        if (tags_->sampleMedian(
                ik_reference_frame_, base_frame, out_tf, timeout,
                std::chrono::milliseconds(std::max(100, stack_tag_dwell_ms_)),
                not_before, static_cast<std::size_t>(stack_tag_samples_),
                stack_tag_max_spread_m_, cycle_name))
        {
            return true;
        }
        RCLCPP_WARN(
            get_logger(),
            "[%s] sem mediana confiavel — caindo para leitura unica (menos precisa).",
            cycle_name.c_str());
    }
    return tags_->sampleMedian(
        ik_reference_frame_, base_frame, out_tf, timeout,
        std::chrono::milliseconds(0), not_before, 1, 0.0, cycle_name + " (1 leitura)");
}

auto PlaceActionServer::placeStackedOnFrame(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & base_frame,
    const std::string & table_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const manip_task_execution::StackTargetKind kind,
    const std::string & ws) -> StackOutcome
{
    using manip_task_execution::StackTargetKind;
    // 2026-10-21: kReference (tag 200 no tampo) = mesmo fluxo com a cota
    // tag + folga + cubo; kCube = stack_place_z_offset de sempre. O yaw
    // atual dos dedos alimenta o alinhamento de 90 graus (stack_align_yaw).
    const double z_offset = stackTcpZOffset(kind);
    const std::optional<double> finger_yaw_now = currentFingerYaw(arm);
    // 2026-11-03: base ja lida de garra vazia (preObserveStackBase) — usa
    // essa leitura e NAO rele com o bloco na garra (lateral, TCP2 e j1
    // abaixo sao pulados: existiam para reler de perto).
    const bool preseen = stack_preseen_base_ && stack_preseen_base_->frame == base_frame;
    geometry_msgs::msg::TransformStamped base_tf;
    bool from_memory = false;
    if (preseen) {
        base_tf = stack_preseen_base_->tf;
        publishStage(goal_handle, "stack_using_preseen_base");
        RCLCPP_INFO(
            get_logger(), "[STACK] usando a leitura de garra vazia de %s (sem reler com o bloco).",
            base_frame.c_str());
    } else {
        publishStage(goal_handle, "stack_detecting_base");
        tags_->waitForCameraStream("PLACE");
    }
    if (!preseen &&
        !stackReadBase(base_frame, base_tf, std::nullopt, "stack detect " + base_frame))
    {
        bool seen = false;
        // 2026-10-21: tag de referencia fora do quadro de pegar_obj -
        // varredura lateral, como o container por cor.
        if (isReferenceKind(kind) && container_search_lateral_) {
            seen = searchTagLateral(arm, base_frame, base_tf, stack_arm_moved_, goal_handle, "stack");
            if (cancellationRequested()) {
                return StackOutcome::kMoveFailed;
            }
        }
        // 2026-10-21: base ocluida pelo cubo na garra / fora do quadro -
        // ultimo registro 'stack:' dela na memoria da WS.
        if (!seen && kind == StackTargetKind::kCube && stack_memory_fallback_ &&
            stackBaseFromMemory(ws, base_frame, base_tf))
        {
            from_memory = true;
        }
        if (!seen && !from_memory) {
            return StackOutcome::kBaseNotSeen;
        }
    }
    // Com a base pela memoria as releituras esperam pouco (a tag
    // provavelmente continua ocluida); se uma vier, ela vence.
    const auto read_timeout = [&]() {
            return from_memory ? verifyTimeout() : std::chrono::milliseconds(5000);
        };
    RCLCPP_INFO(
        get_logger(), "[STACK] base %s <- %s: x=%.4f y=%.4f z=%.4f",
        ik_reference_frame_.c_str(), base_frame.c_str(),
        base_tf.transform.translation.x, base_tf.transform.translation.y,
        base_tf.transform.translation.z);

    // Mesmo pre-alinhamento lateral do place por TF (tag_direita/esquerda
    // sao poses altas: a camera no punho segue vendo a base por cima do
    // bloco carregado).
    constexpr double kTagXNearZero = 0.1;
    if (!preseen && std::abs(base_tf.transform.translation.x) > kTagXNearZero) {
        publishStage(goal_handle, "stack_pre_approach");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(
            base_tf.transform.translation.x > 0.0 ? "tag_direita" : "tag_esquerda");
        stack_arm_moved_ = true;
        if (!motion_->planAndExecute(arm, "stack go tag_lateral")) {
            return StackOutcome::kMoveFailed;
        }
        const rclcpp::Time parou_lateral = this->get_clock()->now();
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
            return StackOutcome::kMoveFailed;
        }
        if (stackReadBase(
                base_frame, base_tf, parou_lateral, "stack final " + base_frame,
                read_timeout()))
        {
            from_memory = false;
        } else if (!from_memory) {
            return StackOutcome::kBaseNotSeen;
        }
    }

    // Guarda: a base tem que estar A FRENTE do braco (na mesa), nao numa
    // parede/prateleira atras ou sob o robo.
    if (base_tf.transform.translation.y < 0.10) {
        RCLCPP_WARN(
            get_logger(),
            "[STACK] base %s em y=%.3f (atras/sob o braco) — nao empilho.",
            base_frame.c_str(), base_tf.transform.translation.y);
        return StackOutcome::kBaseNotSeen;
    }

    // TCP = centro da base + correcao fixa da escadinha
    // (stack_place_*_offset_m), so' em tag real (tag_<n>).
    const Eigen::Vector3d xy_corr =
        manip_task_execution::tagIdFromFrame(base_frame) ?
        Eigen::Vector3d(stack_place_x_offset_m_, stack_place_y_offset_m_, 0.0) :
        Eigen::Vector3d::Zero();
    // Pilha no mesmo ponto (2026-11-19): primeiro cubo da cadeia e
    // quantos cubos ha' ate' a base, pela memoria.
    std::optional<manip_task_execution::StackMemoryEntry> raiz;
    int niveis_ate_base = 0;
    if (kind == StackTargetKind::kCube &&
        this->get_parameter("stack_mesmo_ponto").as_bool())
    {
        const auto mem = stackMemoryEntries(ws);
        raiz = manip_task_execution::findStackRoot(mem, base_frame);
        niveis_ate_base = manip_task_execution::stackLevelFromMemory(mem, base_frame);
        if (!raiz) {
            RCLCPP_INFO(
                get_logger(),
                "[STACK] mesmo ponto: %s sem cadeia na memoria — miro a leitura da tag.",
                base_frame.c_str());
        }
    }
    const double max_desvio =
      this->get_parameter("stack_mesmo_ponto_max_desvio_m").as_double();
    // Retorno EXPLICITO: com auto o lambda devolvia a expressao do Eigen
    // apontando para o temporario ja destruido (alvo lixo, "fora de alcance").
    auto target_from = [&](const geometry_msgs::msg::TransformStamped & tf) -> Eigen::Vector3d {
            const Eigen::Vector3d lida(
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z);
            if (raiz && niveis_ate_base >= 1) {
                const Eigen::Vector3d topo_base(
                    raiz->x, raiz->y,
                    raiz->z + static_cast<double>(niveis_ate_base - 1) * cube_height_m_);
                const double desvio = std::hypot(lida.x() - raiz->x, lida.y() - raiz->y);
                if (desvio <= max_desvio) {
                    RCLCPP_INFO(
                        get_logger(),
                        "[STACK] mesmo ponto: xy do 1o cubo (%s) [%.3f %.3f], topo da base "
                        "z=%.3f (%d nivel(is)); leitura da tag a %.1f cm dali, z lido %.3f.",
                        raiz->tag_frame.c_str(), raiz->x, raiz->y, topo_base.z(),
                        niveis_ate_base, desvio * 100.0, lida.z());
                    return topo_base + Eigen::Vector3d(0.0, 0.0, z_offset) + xy_corr;
                }
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] mesmo ponto: leitura de %s a %.1f cm do 1o cubo (limite %.1f) — "
                    "uso a leitura.",
                    base_frame.c_str(), desvio * 100.0, max_desvio * 100.0);
            }
            return lida + Eigen::Vector3d(0.0, 0.0, z_offset) + xy_corr;
        };
    Eigen::Vector3d target = target_from(base_tf);
    if (xy_corr.norm() > 1e-6) {
        RCLCPP_INFO(
            get_logger(),
            "[STACK] correcao da escadinha no TCP: dx=%+.1f dy=%+.1f mm (manip_base_link).",
            xy_corr.x() * 1000.0, xy_corr.y() * 1000.0);
    }
    // Pela memoria nao ha' yaw: mantem a linha dos dedos atual.
    double base_yaw = from_memory ? finger_yaw_now.value_or(0.0) : manip_task_execution::TagPerception::yaw(base_tf);

    // Nivel da pilha (2026-10-21): cubos abaixo pela cadeia 'stack:' da
    // memoria (base sem registro conta como 1 cubo). So' aviso: o
    // alcance real quem decide e' a IK (fila de alcance).
    {
        const int cubes_below =
            kind == StackTargetKind::kCube ? std::max(1, stackLevelForFrame(ws, base_frame)) : 0;
        const int new_level = cubes_below + 1;
        RCLCPP_INFO(
            get_logger(),
            "[STACK] nivel do cubo novo: %d (%d cubo(s) abaixo; tag base z=%.3f; topo "
            "esperado z=%.3f)",
            new_level, cubes_below, base_tf.transform.translation.z,
            manip_task_execution::expectedPileTopZ(
                base_tf.transform.translation.z, 1, cube_height_m_));
        if (new_level > stack_max_level_) {
            RCLCPP_WARN(
                get_logger(),
                "[STACK] nivel %d acima de stack_max_level=%d - tentando mesmo assim.",
                new_level, stack_max_level_);
        }
    }

    // Fase TCP2 (2026-08-31, pedido do operador): mesma pre-aproximacao
    // do pick — IK com o frame tcp2 como ferramenta (a garra para ~13 cm
    // antes do alvo), re-detecta a base dali e recalcula alvo/yaw da TF
    // fresca. Falha nao e' fatal (WARN e segue com a ultima vista).
    if (!preseen && stack_pre_ik_tcp2_ && stack_pre_ik_tcp2_z_ > 0.0) {
        manip_task_execution::ArmModel tcp2_model{};
        tcp2_model.tcp_z = stack_pre_ik_tcp2_z_;
        std::array<double, 5> q_pre{};
        bool pre_ok = false;
        double tilt_pre = 0.0;
        for (const double tilt : manip_task_execution::tiltLadderRad(stack_tilt_ladder_deg_)) {
            if (manip_task_execution::solveIk(target, tilt, 0.0, q_pre, tcp2_model)) {
                pre_ok = true;
                tilt_pre = tilt;
                break;
            }
        }
        if (pre_ok) {
            q_pre[4] = wristForCubeYaw(base_yaw, q_pre[0], tilt_pre, finger_yaw_now);
            publishStage(goal_handle, "stack_pre_ik_tcp2");
            RCLCPP_INFO(
                get_logger(),
                "[STACK] pre-ponto TCP2 (tcp_z %.2f, %.0f graus): garra ~%.0f mm antes do alvo para re-detectar.",
                stack_pre_ik_tcp2_z_, tilt_pre * 180.0 / M_PI,
                (stack_pre_ik_tcp2_z_ - manip_task_execution::ArmModel{}.tcp_z) * 1000.0);
            stack_arm_moved_ = true;
            if (!motion_->moveToJoints(arm, q_pre, "stack pre tcp2 " + base_frame)) {
                return StackOutcome::kMoveFailed;
            }
            publishStage(goal_handle, "stack_re_detecting_at_tcp2");
            // not_before = instante em que o braco parou: proibe que a
            // "re-deteccao de perto" devolva a leitura tirada de longe.
            const rclcpp::Time parou_tcp2 = this->get_clock()->now();
            if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
                return StackOutcome::kMoveFailed;
            }
            geometry_msgs::msg::TransformStamped fresh;
            if (stackReadBase(
                    base_frame, fresh, parou_tcp2, "stack re_detect_tcp2 " + base_frame,
                    read_timeout()))
            {
                from_memory = false;
                base_tf = fresh;
                target = target_from(base_tf);
                base_yaw = manip_task_execution::projectedFrameYaw(
                    Eigen::Quaterniond(
                        base_tf.transform.rotation.w, base_tf.transform.rotation.x,
                        base_tf.transform.rotation.y, base_tf.transform.rotation.z)
                    .toRotationMatrix());
            } else {
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] pre-ponto TCP2: sem TF fresca de %s — sigo com a ultima vista.",
                    base_frame.c_str());
            }
        } else {
            RCLCPP_WARN(
                get_logger(), "[STACK] pre-ponto TCP2 sem solucao de IK — sigo direto para a descida.");
        }
    }
    // =================================================================
    // MESMA LOGICA DO PICK (2026-09-16, pedido do operador).
    //
    // O que o pick faz e o empilhamento nao fazia: a IK LE A TF NA HORA
    // (solveCustomIkForTag faz o lookup dentro dela), entao a solucao sai
    // sempre da ultima vista da tag — nao de um alvo congelado. Depois ele
    // gira SO A J1 para o azimute do alvo, re-le a TF com a camera ja
    // apontada e RECALCULA a IK antes de descer ("de longe a camera erra o
    // ponto; de perto acerta"). Aqui a escada abaixo faz o mesmo, usando o
    // stackReadBase (mediana) como fonte da TF.
    // =================================================================
    enum class Ladder { kOk, kNoSolution };
    std::array<double, 5> q_final{};
    std::array<double, 5> q_lift{};
    double tilt_used = 0.0;
    // Compensacao de inclinacao em z (rodada 2): so' na tag de referencia
    // (folga de 5 mm sobre o adesivo; a 30 graus a quina baixa do cubo
    // desce 4,9 mm). kCube segue com o stack_place_z_offset de sempre.
    const double comp_w = isReferenceKind(kind) ? cube_height_m_ : 0.0;
    double z_comp = 0.0;

    auto solve_ladder =
        [&](std::array<double, 5> & q_f, std::array<double, 5> & q_l, double & tilt_out,
            double & yaw_out, Eigen::Vector3d & target_out,
            const std::optional<rclcpp::Time> & not_before, const std::string & label) -> Ladder {
            geometry_msgs::msg::TransformStamped tf_now;
            if (preseen) {
                target_out = target;
                yaw_out = base_yaw;
            } else if (stackReadBase(base_frame, tf_now, not_before, label, read_timeout())) {
                from_memory = false;
                target_out = target_from(tf_now);
                yaw_out = manip_task_execution::projectedFrameYaw(
                    Eigen::Quaterniond(
                        tf_now.transform.rotation.w, tf_now.transform.rotation.x,
                        tf_now.transform.rotation.y, tf_now.transform.rotation.z)
                    .toRotationMatrix());
            } else {
                // Sem leitura nova (o cubo carregado tapa a camera a ~13 cm):
                // segue com a ULTIMA MEDIDA BOA (2026-09-16). Reler e' melhoria
                // oportunista; falhar em reler nunca pode piorar o resultado.
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] %s: sem leitura nova de %s — sigo com a ultima medida boa "
                    "[%.3f %.3f %.3f].",
                    label.c_str(), base_frame.c_str(), target.x(), target.y(), target.z());
                target_out = target;
                yaw_out = base_yaw;
            }
            for (const double tilt : manip_task_execution::tiltLadderRad(stack_tilt_ladder_deg_)) {
                const double dz = comp_w > 0.0 ?
                    manip_task_execution::tiltDropZCompensation(tilt, comp_w, cube_height_m_) : 0.0;
                const Eigen::Vector3d cmd = target_out + Eigen::Vector3d(0.0, 0.0, dz);
                const Eigen::Vector3d lift = cmd + Eigen::Vector3d(0.0, 0.0, stack_pre_lift_m_);
                if (manip_task_execution::solveIk(cmd, tilt, 0.0, q_f) &&
                    manip_task_execution::solveIk(lift, tilt, 0.0, q_l))
                {
                    tilt_out = tilt;
                    z_comp = dz;
                    return Ladder::kOk;
                }
            }
            return Ladder::kNoSolution;
        };

    const bool solved =
        solve_ladder(q_final, q_lift, tilt_used, base_yaw, target, std::nullopt,
                     "stack ladder " + base_frame) == Ladder::kOk;
    if (!solved) {
        // Base VISTA, sem IK em nenhuma inclinacao, braco ainda longe da
        // pilha: fora de alcance (fila de alcance, 2026-08-28). O
        // chamador decide entre sair cedo e o fallback da mesa.
        RCLCPP_ERROR(
            get_logger(),
            "[STACK] IK propria nao achou solucao (com pre-pose) para "
            "[%.3f %.3f %.3f] em %s — fora de alcance.",
            target.x(), target.y(), target.z(), ik_reference_frame_.c_str());
        last_unreachable_targets_ = {target};
        return StackOutcome::kUnreachable;
    }
    q_final[4] = wristForCubeYaw(base_yaw, q_final[0], tilt_used, finger_yaw_now);
    q_lift[4] = wristForCubeYaw(base_yaw, q_lift[0], tilt_used, finger_yaw_now);
    RCLCPP_INFO(
        get_logger(),
        "[STACK] alvo [%.3f %.3f %.3f] (base z=%.3f + %.3f; compensacao de inclinacao "
        "%+.1f mm), ferramenta a %.0f graus, yaw base=%.3f -> pre-pose j "
        "[%.3f %.3f %.3f %.3f %.3f], final j [%.3f %.3f %.3f %.3f %.3f]",
        target.x(), target.y(), target.z(), base_tf.transform.translation.z,
        z_offset, z_comp * 1000.0, tilt_used * 180.0 / M_PI, base_yaw,
        q_lift[0], q_lift[1], q_lift[2], q_lift[3], q_lift[4],
        q_final[0], q_final[1], q_final[2], q_final[3], q_final[4]);

    // --- Fase j1 + recalculo, igual ao pick ---
    // Gira SO a j1 ate o azimute da base (resto parado) e, com a camera ja
    // apontada, le a TF de novo e refaz a IK. Aqui o `not_before` importa
    // ainda mais que no pick: sem ele a "re-leitura" poderia devolver a
    // medida de antes de a j1 girar, e o recalculo nao mudaria nada.
    std::vector<double> cur_j;
    if (arm->getCurrentState(2.0)) {
        cur_j = arm->getCurrentJointValues();
    }
    if (cur_j.size() >= 5) {
        std::array<double, 5> so_j1{cur_j[0], cur_j[1], cur_j[2], cur_j[3], cur_j[4]};
        so_j1[0] = q_final[0];
        if (std::abs(so_j1[0] - cur_j[0]) > 1e-3) {
            publishStage(goal_handle, "stack_j1_aim");
            stack_arm_moved_ = true;
            if (!motion_->moveToJoints(arm, so_j1, "stack aim j1 " + base_frame)) {
                return StackOutcome::kMoveFailed;
            }
        }
    }
    // Base lida de garra vazia (2026-11-03): o giro da j1 fica (mesmo
    // caminho de sempre ate a pilha), a re-leitura sai.
    if (preseen) {
        RCLCPP_INFO(
            get_logger(), "[STACK] base lida de garra vazia - sem re-leitura apos a j1.");
    } else if (cur_j.size() >= 5) {
        publishStage(goal_handle, "stack_re_detecting_after_j1");
        const rclcpp::Time parou_j1 = this->get_clock()->now();
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
            return StackOutcome::kMoveFailed;
        }
        std::array<double, 5> q_f2{};
        std::array<double, 5> q_l2{};
        double tilt2 = 0.0;
        double yaw2 = 0.0;
        Eigen::Vector3d target2 = target;
        const Ladder pass2 = solve_ladder(
            q_f2, q_l2, tilt2, yaw2, target2, parou_j1,
            "stack re_detect_after_j1 " + base_frame);
        if (pass2 == Ladder::kOk) {
            const Eigen::Vector3d d = target2 - target;
            RCLCPP_INFO(
                get_logger(),
                "[STACK] IK recalculada apos a j1: alvo moveu dx=%+.1f dy=%+.1f dz=%+.1f mm "
                "(inclinacao %.0f -> %.0f graus)",
                d.x() * 1000.0, d.y() * 1000.0, d.z() * 1000.0,
                tilt_used * 180.0 / M_PI, tilt2 * 180.0 / M_PI);
            q_final = q_f2;
            q_lift = q_l2;
            tilt_used = tilt2;
            base_yaw = yaw2;
            target = target2;
            q_final[4] =
                wristForCubeYaw(base_yaw, q_final[0], tilt_used, finger_yaw_now);
            q_lift[4] =
                wristForCubeYaw(base_yaw, q_lift[0], tilt_used, finger_yaw_now);
        } else {
            RCLCPP_WARN(
                get_logger(),
                "[STACK] apos a j1, de perto a IK NAO resolve — alvo fora de alcance.");
            last_unreachable_targets_ = {target2};
            return StackOutcome::kUnreachable;
        }
    } else {
        RCLCPP_WARN(get_logger(), "[STACK] sem estado atual — aproximacao em movimento unico.");
    }

    publishStage(goal_handle, "stack_pre_pose");
    // Todas as juntas juntas (pedido do operador 2026-08-24) — sem o
    // "j2 por ultimo" dos slots.
    if (!motion_->moveToJoints(arm, q_lift, "stack pre-pose above " + base_frame)) {
        return StackOutcome::kMoveFailed;
    }
    stack_lift_q_ = q_lift;  // subida apos soltar

    publishStage(goal_handle, "stack_final_approach");
    if (!motion_->moveToJoints(arm, q_final, "stack descend onto " + base_frame)) {
        return StackOutcome::kMoveFailed;
    }

    // Conferencia de chegada DESLIGADA por padrao (2026-09-16): quando o cubo
    // toca o de baixo o braco para e o erro de FK sobe, e o check reprovava
    // justamente o contato (o sucesso). O erro so' vai para o log;
    // stack_arrival_tolerance_m > 0 religa a recusa.
    const Eigen::Vector3d target_cmd = target + Eigen::Vector3d(0.0, 0.0, z_comp);
    Eigen::Vector3d actual = target_cmd;
    const double err = tcpErrorByFk(arm, target_cmd, &actual);
    if (err >= 0.0) {
        RCLCPP_INFO(
            get_logger(),
            "[STACK] erro de FK na chegada: %.1f cm (informativo; contato com o cubo de "
            "baixo faz este numero subir e isso e' esperado).",
            err * 100.0);
    }
    if (stack_arrival_tolerance_m_ > 0.0 && (err < 0.0 || err > stack_arrival_tolerance_m_)) {
        RCLCPP_WARN(
            get_logger(),
            "[STACK] chegada %s (tolerancia %.1f cm) — nao solto em cima da pilha.",
            err < 0.0 ? "sem joint_states para conferir"
                      : (std::to_string(err * 100.0).substr(0, 4) + " cm do alvo").c_str(),
            stack_arrival_tolerance_m_ * 100.0);
        (void)motion_->moveToJoints(arm, q_lift, "stack back up (arrival)");
        stack_lift_q_.reset();
        return StackOutcome::kNoIk;
    }

    // Memoria (2026-10-21): z do TOPO do cubo solto (cadeia 'stack:'), nao
    // a FK do TCP; a verificacao apos soltar troca pelo valor VISTO.
    // xy = centro da base (o TCP foi deslocado por xy_corr para o cubo
    // cair ali); memoria/verificacao sem a correcao.
    const Eigen::Vector3d expected_top(
        target.x() - xy_corr.x(), target.y() - xy_corr.y(),
        target.z() - z_offset + cube_height_m_);
    last_slot_decision_ = SlotDecision{
        "stack:" + base_frame, table_pose, target, 0.0, expected_top};
    const double err_xy =
        err < 0.0 ? -1.0 : std::hypot(actual.x() - target.x(), actual.y() - target.y());
    // tcp_target = alvo NOMINAL (a re-soltura recalcula a compensacao).
    post_release_check_ = PostReleaseCheck{
        base_frame, kind, expected_top, base_yaw, target, err_xy};
    RCLCPP_INFO(
        get_logger(), "[STACK] em posicao sobre %s — soltando.", base_frame.c_str());
    return StackOutcome::kOk;
}

// =====================================================================
// OLHAR A BASE DA PILHA ANTES DE PEGAR O BLOCO (2026-11-03, pedido do
// operador).
//
// Antes o braco pegava o bloco no container de bordo e SO DEPOIS
// procurava a base (tag 200 ou o cubo de baixo): com o bloco na garra na
// frente da camera do punho, as re-leituras de perto falhavam e valia a
// de longe (ou a memoria). Agora, de GARRA VAZIA: pegar_obj -> (lateral)
// -> pre-ponto TCP2, lendo a base pela mediana em cada parada e ficando
// com a ultima (a mais de perto). A base do robo nao se move ate a
// soltura, entao a TF em ik_reference_frame_ continua valendo e
// placeStackedOnFrame empilha direto por ela. Nao vista aqui = fluxo
// antigo (le depois de pegar). So' retorna false se cancelado.
// =====================================================================
bool PlaceActionServer::preObserveStackBase(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & base_frame,
    const manip_task_execution::StackTargetKind kind,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const bool pp_slot)
{
    using manip_task_execution::StackTargetKind;
    stack_preseen_base_.reset();
    pp_slot_ocupado_.clear();
    publishStage(goal_handle, "stack_pre_observe");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pegar_obj");
    if (!motion_->planAndExecute(arm, "go pegar_obj (olhar a base da pilha)")) {
        RCLCPP_WARN(
            get_logger(),
            "[STACK] nao cheguei a pegar_obj para olhar a base — leio depois de pegar o bloco.");
        return !cancellationRequested();
    }
    tags_->waitForCameraStream("PLACE");
    const rclcpp::Time parou = this->get_clock()->now();
    if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
        return false;
    }

    geometry_msgs::msg::TransformStamped tf;
    bool moved = false;  // saiu de pegar_obj (volta antes do container)
    bool seen = stackReadBase(base_frame, tf, parou, "stack pre_observe " + base_frame);
    if (!seen && isReferenceKind(kind) && container_search_lateral_) {
        seen = searchTagLateral(arm, base_frame, tf, moved, goal_handle, "stack_pre");
    }
    if (cancellationRequested()) {
        return false;
    }
    // 2026-11-17 (pedido do operador: "no place o robo nunca vai holonomico
    // para ajudar"): slot da PP fora do eixo do robo => sai pela fila de
    // alcance (unreachable + passo sugerido) de garra vazia, com o bloco
    // ainda no pote; quem chamou anda a base de lado e pede o place de
    // novo, ja' alinhado. Na tentativa final segue como esta'.
    const double pp_x = tf.transform.translation.x;
    if (pp_slot && seen && pp_alinhar_base_m_ > 0.0 && std::abs(pp_x) > pp_alinhar_base_m_ &&
        unreachable_bailout_enabled_ && !goal_handle->get_goal()->final_attempt)
    {
        // + = esquerda; x > 0 = slot a' direita. Curso do nudge: 0,10 a 0,25 m.
        last_suggested_shift_m_ = -std::copysign(std::clamp(std::abs(pp_x), 0.10, 0.25), pp_x);
        last_failure_unreachable_ = true;
        last_place_failure_reason_ = "alvo_fora_de_alcance";
        RCLCPP_WARN(
            get_logger(),
            "[PP] %s a %+.3f m do eixo do robo (limite %.2f): peco a base %+.2f m de lado "
            "antes de pegar o bloco.",
            base_frame.c_str(), pp_x, pp_alinhar_base_m_, last_suggested_shift_m_);
        return true;
    }
    // Mesmo pre-alinhamento lateral do placeStackedOnFrame.
    constexpr double kTagXNearZero = 0.1;
    if (seen && !moved && std::abs(tf.transform.translation.x) > kTagXNearZero) {
        publishStage(goal_handle, "stack_pre_observe_lateral");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(tf.transform.translation.x > 0.0 ? "tag_direita" : "tag_esquerda");
        moved = true;
        if (motion_->planAndExecute(arm, "stack pre_observe tag_lateral")) {
            const rclcpp::Time parou_lateral = this->get_clock()->now();
            if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
                return false;
            }
            geometry_msgs::msg::TransformStamped fresh;
            if (stackReadBase(
                    base_frame, fresh, parou_lateral, "stack pre_observe lateral " + base_frame))
            {
                tf = fresh;
            }
        }
    }

    if (seen && tf.transform.translation.y < 0.10) {
        RCLCPP_WARN(
            get_logger(), "[STACK] base %s em y=%.3f (atras/sob o braco) — descartada.",
            base_frame.c_str(), tf.transform.translation.y);
        seen = false;
    }

    // De perto, ainda de garra vazia: o pre-ponto TCP2 do empilhamento.
    if (seen && stack_pre_observe_tcp2_ && stack_pre_ik_tcp2_z_ > 0.0) {
        // Slot da PP: olha por cima do FURO (antes da tag), nao da tag, para
        // ele caber inteiro na imagem.
        const Eigen::Vector3d recuo_furo = pp_slot ?
            Eigen::Vector3d(
            pp_tag_ate_o_furo_m_ * manip_task_execution::ppAxisAwayFromRobot(manip_task_execution::TagPerception::position(tf), manip_task_execution::TagPerception::yaw(tf))) :
            Eigen::Vector3d(0.0, 0.0, 0.0);
        const int max_olhadas = pp_slot ? 1 : static_cast<int>(std::max<int64_t>(
            1, this->get_parameter("stack_pre_observe_max_olhadas").as_int()));
        const double conv_xy =
            this->get_parameter("stack_pre_observe_converge_xy_m").as_double();
        const double conv_z =
            this->get_parameter("stack_pre_observe_converge_z_m").as_double();
        for (int olhada = 1; olhada <= max_olhadas; ++olhada) {
            if (cancellationRequested()) {
                return false;
            }
            const Eigen::Vector3d target =
                manip_task_execution::TagPerception::position(tf) + Eigen::Vector3d(0.0, 0.0, stackTcpZOffset(kind)) - recuo_furo;
            manip_task_execution::ArmModel tcp2_model{};
            tcp2_model.tcp_z = stack_pre_ik_tcp2_z_;
            bool lida = false;       // leitura fresca nesta olhada
            bool convergiu = false;  // concorda com a leitura que mirou esta olhada
            std::array<double, 5> q_pre{};
            bool pre_ok = false;
            double tilt_pre = 0.0;
            for (const double tilt : manip_task_execution::tiltLadderRad(stack_tilt_ladder_deg_)) {
                if (manip_task_execution::solveIk(target, tilt, 0.0, q_pre, tcp2_model)) {
                    pre_ok = true;
                    tilt_pre = tilt;
                    break;
                }
            }
            if (pre_ok) {
                // Slot da PP: camera virada para a frente (ppYawCameraParaFrente).
                q_pre[4] = pp_slot ?
                    std::remainder(
                    q_pre[0] + M_PI -
                    manip_task_execution::ppCameraForwardYaw(manip_task_execution::ppAxisAwayFromRobot(manip_task_execution::TagPerception::position(tf), manip_task_execution::TagPerception::yaw(tf))),
                    2.0 * M_PI) :
                    wristForCubeYaw(manip_task_execution::TagPerception::yaw(tf), q_pre[0], tilt_pre, currentFingerYaw(arm));
                publishStage(goal_handle, "stack_pre_observe_tcp2");
                moved = true;
                if (!motion_->moveToJoints(arm, q_pre, "stack pre_observe tcp2 " + base_frame)) {
                    break;
                }
                {
                    const rclcpp::Time parou_tcp2 = this->get_clock()->now();
                    if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
                        return false;
                    }
                    geometry_msgs::msg::TransformStamped fresh;
                    if (stackReadBase(
                            base_frame, fresh, parou_tcp2, "stack pre_observe tcp2 " + base_frame))
                    {
                        const Eigen::Vector3d d = manip_task_execution::TagPerception::position(fresh) - manip_task_execution::TagPerception::position(tf);
                        RCLCPP_INFO(
                            get_logger(),
                            "[STACK] leitura de perto %d/%d (garra vazia): base moveu dx=%+.1f "
                            "dy=%+.1f dz=%+.1f mm em relacao a %s.",
                            olhada, max_olhadas, d.x() * 1000.0, d.y() * 1000.0, d.z() * 1000.0,
                            olhada == 1 ? "de longe" : "olhada anterior");
                        tf = fresh;
                        convergiu = std::hypot(d.x(), d.y()) <= conv_xy &&
                          std::abs(d.z()) <= conv_z;
                        lida = true;
                    } else {
                        RCLCPP_WARN(
                            get_logger(),
                            "[STACK] pre-ponto TCP2 (garra vazia): sem TF fresca de %s — fico com a %s.",
                            base_frame.c_str(), olhada == 1 ? "de longe" : "olhada anterior");
                    }
                    // PP: de garra vazia e de perto o furo aparece INTEIRO. O
                    // pp_furo_node mede o centro dele em relacao a' tag e guarda.
                    if (pp_slot) {
                        const PpMedida m = ppMedir(base_frame);
                        // Com a garra vazia, tag de bloco em cima do slot = slot ocupado
                        // (AMT: plano errado ou bloco que nao saiu). Nao soltar em cima.
                        if (m.texto.find("ocupado=") != std::string::npos) {
                            pp_slot_ocupado_ = base_frame;
                            RCLCPP_WARN(
                                get_logger(), "[PP] %s esta' OCUPADO (%s) - nao vou soltar ali.",
                                base_frame.c_str(), m.texto.c_str());
                        }
                        RCLCPP_INFO(
                            get_logger(), "[PP] furo de %s visto de garra vazia: %s (%s)",
                            base_frame.c_str(), m.furo_visto ? "INTEIRO, centro medido" : "NAO medido",
                            m.texto.c_str());
                    }
                }
            } else {
                RCLCPP_WARN(
                    get_logger(), "[STACK] pre-ponto TCP2 sem IK — fico com a leitura %s.",
                    olhada == 1 ? "de pegar_obj" : "da olhada anterior");
                break;
            }
            if (!lida || pp_slot) {
                break;
            }
            if (convergiu) {
                RCLCPP_INFO(
                    get_logger(),
                    "[STACK] ponto de %s CONFERIDO na olhada %d: duas leituras seguidas "
                    "concordam (xy <= %.0f mm, z <= %.0f mm).",
                    base_frame.c_str(), olhada, conv_xy * 1000.0, conv_z * 1000.0);
                break;
            } else if (olhada == max_olhadas && max_olhadas > 1) {
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] ponto de %s NAO convergiu em %d olhadas de perto — uso a ultima.",
                    base_frame.c_str(), max_olhadas);
            }
        }  // for olhada
    }
    if (cancellationRequested()) {
        return false;
    }

    if (seen) {
        stack_preseen_base_ = PreseenStackBase{base_frame, tf};
        RCLCPP_INFO(
            get_logger(),
            "[STACK] base %s lida de garra vazia: x=%.4f y=%.4f z=%.4f — agora pego o bloco.",
            base_frame.c_str(), tf.transform.translation.x, tf.transform.translation.y,
            tf.transform.translation.z);
    } else {
        RCLCPP_WARN(
            get_logger(),
            "[STACK] base %s nao vista de garra vazia — leio de novo depois de pegar o bloco.",
            base_frame.c_str());
    }

    // Volta a pegar_obj antes do container (caminho validado), subindo
    // j2/j3 primeiro para nao arrastar nada na mesa.
    if (moved) {
        publishStage(goal_handle, "stack_pre_observe_return");
        std::array<double, 5> q_rest{};
        const bool back_ok = manip_task_execution::ArmMotion::namedPoseJoints(arm, "pegar_obj", q_rest) ?
            motion_->moveJointsFirst(arm, q_rest, {1, 2}, "return pegar_obj after pre_observe") :
            [&]() {
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                return motion_->planAndExecute(arm, "return pegar_obj after pre_observe");
            }();
        if (!back_ok) {
            RCLCPP_WARN(
                get_logger(), "[STACK] nao voltei a pegar_obj apos olhar a base — sigo para o container.");
        }
    }
    return !cancellationRequested();
}

/// Cota do TCP acima da tag alvo na soltura, por tipo de alvo (o TCP fica
/// no plano da face de CIMA do cubo carregado - convencao do pick).
double PlaceActionServer::stackTcpZOffset(manip_task_execution::StackTargetKind kind) const
{
    using manip_task_execution::StackTargetKind;
    switch (kind) {
        case StackTargetKind::kReference:
            return cube_height_m_ + ref_drop_clearance_m_;
        default:
            return stack_place_z_offset_;
    }
}

/// Tag no TAMPO (sem cubo embaixo): a de referencia da pilha.
bool PlaceActionServer::isReferenceKind(manip_task_execution::StackTargetKind kind) const
{
    return kind == manip_task_execution::StackTargetKind::kReference;
}
