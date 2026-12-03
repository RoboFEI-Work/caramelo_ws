// Place em CONTAINER por cor: acha o container (vermelho/azul) pela camera,
// escolhe um dos lugares dentro dele, calcula a altura e solta.
#include "place_action_server.hpp"

/// Desloca `target` (x,y) para um dos candidatos de
/// container_slot_offsets_{long,short}_m, expressos no eixo longo/curto do
/// container (yaw do frame). Sem bloco anterior na memoria: candidato 0.
/// Com blocos: o candidato mais longe do bloco mais proximo — robusto ao
/// sinal do yaw (pode virar 180 graus entre deteccoes) e a onde o 1o caiu.
/// 2026-11-25: correcao de z do alvo do container para a table_pose
/// (prefixo mais longo de container_z_extra_mesas); 0 se nenhuma casa.
double PlaceActionServer::containerZExtraForTable(const std::string & table_pose)
{
    return zExtraForTable(
        table_pose, "container_z_extra_mesas", "container_z_extra_m", "CONTAINER");
}

std::vector<Eigen::Vector2d> PlaceActionServer::containerSlotCandidates(
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const std::string & frame,
    double frame_yaw,
    const Eigen::Vector3d & target,
    double * extra_z_out)
{
    if (extra_z_out) {
        *extra_z_out = 0.0;
    }
    const bool empilha =
      this->get_parameter("container_empilha_no_primeiro").as_bool();
    // Lidos na hora (2026-11-19): ros2 param set vale no proximo place.
    container_slot_offsets_long_m_ =
      this->get_parameter("container_slot_offsets_long_m").as_double_array();
    container_slot_offsets_short_m_ =
      this->get_parameter("container_slot_offsets_short_m").as_double_array();
    const auto & offs_l = container_slot_offsets_long_m_;
    const auto & offs_s = container_slot_offsets_short_m_;
    if (offs_l.empty()) {
        return {Eigen::Vector2d(target.x(), target.y())};
    }
    std::vector<Eigen::Vector2d> prior;
    const std::string ws = manip_task_execution::normalizedWs(goal_handle->get_goal()->ws);
    // Memoria gravada no frame da pose de docking; a base ja pode ter
    // andado de lado (fila de alcance, 2026-08-28): ponto fixo na mesa
    // aparece em x + offset no manip_base_link de agora.
    const double offset = base_shift_total_.load(std::memory_order_relaxed);
    if (slot_memory_enabled_ && !ws.empty()) {
        std::vector<manip_task_execution::TableSlotRecord> records;
        std::string err;
        if (container_state_store_->getTableSlotsUsed(
                ws, slot_memory_ttl_sec_, this->get_clock()->now().seconds(), &records, &err))
        {
            for (const auto & rec : records) {
                if (rec.slot == frame && rec.frame == ik_reference_frame_) {
                    prior.emplace_back(rec.x + offset, rec.y);
                }
            }
        } else {
            RCLCPP_WARN(get_logger(), "[CONTAINER] memoria de slots ilegivel (%s) — solto no candidato 0.", err.c_str());
        }
    }
    const double c = std::cos(frame_yaw);
    const double sn = std::sin(frame_yaw);
    std::vector<Eigen::Vector2d> cands;
    for (std::size_t k = 0; k < offs_l.size(); ++k) {
        const double dl = offs_l[k];
        const double ds = k < offs_s.size() ? offs_s[k] : 0.0;
        cands.emplace_back(target.x() + dl * c - ds * sn, target.y() + dl * sn + ds * c);
    }
    std::size_t best = 0;
    double best_score = -1.0;
    if (empilha) {
        // Ordem por chave crescente: sem bloco solto = |deslocamento|
        // (centro primeiro); com bloco solto = distancia ao bloco mais
        // proximo (o ponto onde caiu o 1o, na deteccao de agora).
        const auto chave = [&](std::size_t k) {
            if (prior.empty()) {
                const double ds = k < offs_s.size() ? offs_s[k] : 0.0;
                return std::hypot(offs_l[k], ds);
            }
            double d = std::numeric_limits<double>::infinity();
            for (const auto & p : prior) {
                d = std::min(d, (cands[k] - p).norm());
            }
            return d;
        };
        std::vector<std::pair<double, std::size_t>> ord;
        for (std::size_t k = 0; k < cands.size(); ++k) {
            ord.emplace_back(chave(k), k);
        }
        std::stable_sort(ord.begin(), ord.end(),
                         [](const auto & a, const auto & b) { return a.first < b.first; });
        best = ord.front().second;
        const double extra_z = prior.empty() ? 0.0 :
          this->get_parameter("container_empilha_extra_z_m").as_double() *
          static_cast<double>(prior.size());
        if (extra_z_out) {
            *extra_z_out = extra_z;
        }
        RCLCPP_INFO(
            get_logger(),
            "[CONTAINER] %zu bloco(s) ja soltos em %s (memoria): candidato %zu/%zu "
            "(%+.3f longo, %+.3f curto) -> [%.3f %.3f]%s",
            prior.size(), frame.c_str(), best + 1, cands.size(),
            offs_l[best], best < offs_s.size() ? offs_s[best] : 0.0,
            cands[best].x(), cands[best].y(),
            prior.empty() ? " — o mais central" :
            (" — em cima do bloco solto (" + std::to_string(ord.front().first * 100.0).substr(0, 4) +
            " cm dele), +" + std::to_string(extra_z * 100.0).substr(0, 3) + " cm de altura").c_str());
        std::vector<Eigen::Vector2d> ranked;
        for (const auto & [chave_k, k] : ord) {
            (void)chave_k;
            ranked.push_back(cands[k]);
        }
        return ranked;
    }
    if (!prior.empty()) {
        for (std::size_t k = 0; k < cands.size(); ++k) {
            double score = std::numeric_limits<double>::infinity();
            for (const auto & p : prior) {
                score = std::min(score, (cands[k] - p).norm());
            }
            if (score > best_score) {
                best_score = score;
                best = k;
            }
        }
    }
    RCLCPP_INFO(
        get_logger(),
        "[CONTAINER] %zu bloco(s) ja soltos em %s (memoria): candidato %zu/%zu "
        "(%+.3f longo, %+.3f curto) -> [%.3f %.3f]%s",
        prior.size(), frame.c_str(), best + 1, cands.size(),
        offs_l[best], best < offs_s.size() ? offs_s[best] : 0.0,
        cands[best].x(), cands[best].y(),
        prior.empty() ? "" : (", " + std::to_string(best_score * 100.0).substr(0, 4) + " cm do bloco mais proximo").c_str());
    // Ordem: preferido, depois os outros por distancia ao bloco mais
    // proximo (maior primeiro) — se o preferido nao tiver IK (28/08: pote
    // longe a direita, +3 cm caia fora do alcance), tenta os seguintes.
    std::vector<std::pair<double, std::size_t>> order;
    for (std::size_t k = 0; k < cands.size(); ++k) {
        double score = 0.0;
        if (!prior.empty()) {
            score = std::numeric_limits<double>::infinity();
            for (const auto & p : prior) {
                score = std::min(score, (cands[k] - p).norm());
            }
        }
        order.emplace_back(k == best ? std::numeric_limits<double>::infinity() : score, k);
    }
    std::stable_sort(order.begin(), order.end(),
                     [](const auto & a, const auto & b) { return a.first > b.first; });
    std::vector<Eigen::Vector2d> ranked;
    for (const auto & [score, k] : order) {
        (void)score;
        ranked.push_back(cands[k]);
    }
    return ranked;
}

// =====================================================================
// CONTAINER POR COR (2026-08-25): soltar o objeto DENTRO do container
// vermelho/azul que a camera ve na mesa de destino. NAO e' o pote a
// bordo (container1..3). Fluxo espelhado em placeStackedOnFrame.
// =====================================================================
std::string PlaceActionServer::containerFrameForColor(const std::string & color) const
{
    if (color == "RED") {
        return container_frame_red_;
    }
    if (color == "BLUE") {
        return container_frame_blue_;
    }
    return "";
}

std::string PlaceActionServer::containerColorPt(const std::string & color)
{
    if (color == "RED") {
        return "vermelho";
    }
    if (color == "BLUE") {
        return "azul";
    }
    return color;
}

/// Cota do TAMPO da mesa (manip_base_link) a partir da pose nomeada: o
/// TCP de soltura fica na cota da face de cima de um cubo apoiado, logo
/// tampo = FK.z - altura do cubo (mesma convencao do empilhamento).
bool PlaceActionServer::tabletopZForPose(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & table_pose,
    double * z_out) const
{
    std::array<double, 5> q{};
    if (!manip_task_execution::ArmMotion::namedPoseJoints(arm, table_pose, q)) {
        return false;
    }
    Eigen::Vector3d p;
    Eigen::Matrix3d rot;
    manip_task_execution::forwardKinematics(q, manip_task_execution::ArmModel{}, p, rot);
    *z_out = p.z() - cube_height_m_;
    return true;
}

/// Publica (latched) a cota da BORDA do container para o detector, antes
/// de qualquer movimento do ciclo — o detector so precisa dela na hora da
/// aproximacao, ~10 s depois.
void PlaceActionServer::publishContainerPlaneZ(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<const PlaceTag::Goal> & goal)
{
    container_plane_z_.reset();
    // Publica para TODO goal em mesa comum (nao so' os com cor): o detector
    // tambem alimenta os obstaculos dos places normais e precisa do plano
    // da mesa ATUAL (o topico e' latched — sem isso ficaria com a mesa
    // anterior ou o default).
    if (isShelfPlaceTarget(goal->table_pose) || isTfPlaceTarget(goal->table_pose) ||
        manip_task_execution::normalizedWs(goal->ws).rfind("WS", 0) != 0)
    {
        if (!goal->container_color.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "[CONTAINER] table_pose '%s' / ws '%s' nao e mesa comum — sem plano da "
                "borda (container por cor so em WS_*).",
                goal->table_pose.c_str(), goal->ws.c_str());
        }
        return;
    }
    double tabletop = 0.0;
    if (!tabletopZForPose(arm, goal->table_pose, &tabletop)) {
        RCLCPP_WARN(
            get_logger(),
            "[CONTAINER] sem juntas da pose '%s' — sem plano da borda; o detector "
            "usa o default dele.",
            goal->table_pose.c_str());
        return;
    }
    // Superficie livre (2026-10-19): o mapa da mesa e' ray-castado no
    // plano do TAMPO (nao da borda do container).
    publishTablePlaneZ(tabletop);
    const double plane_z = tabletop + container_rim_height_m_;
    std_msgs::msg::Float64 msg;
    msg.data = plane_z;
    container_plane_z_pub_->publish(msg);
    container_plane_z_ = plane_z;
    RCLCPP_INFO(
        get_logger(),
        "[CONTAINER] plano da borda em %s: z=%.3f (tampo %.3f + borda %.3f) — "
        "publicado em %s.",
        ik_reference_frame_.c_str(), plane_z, tabletop, container_rim_height_m_,
        container_plane_topic_.c_str());
}

/// dry_run (2026-11-12): so' acha o container e resolve a IK (garra
/// vazia, antes de pegar o bloco); guarda a leitura em container_preseen_
/// e volta sem mover o braco para o alvo. Fora de alcance => kUnreachable.
auto PlaceActionServer::placeIntoContainer(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & color,
    const std::string & table_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    bool dry_run) -> StackOutcome
{
    const std::string frame = containerFrameForColor(color);
    const std::string cor = containerColorPt(color);
    if (frame.empty()) {
        RCLCPP_WARN(
            get_logger(), "[CONTAINER] cor '%s' sem frame configurado — place normal.",
            color.c_str());
        return StackOutcome::kBaseNotSeen;
    }

    // Detector nao esta no ar (ninguem assina o plano da borda): nao
    // faz sentido esperar 3 s pelo TF — place normal direto.
    if (container_plane_z_pub_->get_subscription_count() == 0) {
        RCLCPP_WARN(
            get_logger(),
            "[CONTAINER] container_detector nao esta no ar (sem assinante em %s) — "
            "place normal.",
            container_plane_topic_.c_str());
        return StackOutcome::kBaseNotSeen;
    }

    geometry_msgs::msg::TransformStamped tf;
    if (!dry_run && container_preseen_ && container_preseen_->frame == frame) {
        // 2026-11-12: visto de garra vazia — nao releio com o bloco.
        tf = container_preseen_->tf;
        publishStage(goal_handle, "container_using_preseen");
        RCLCPP_INFO(
            get_logger(), "[CONTAINER] usando a leitura de garra vazia de %s.", frame.c_str());
    } else {
    publishStage(goal_handle, "container_detecting");
    tags_->waitForCameraStream("PLACE");

    const auto detect_timeout = std::chrono::milliseconds(
        static_cast<int>(std::max(0.2, container_detect_timeout_sec_) * 1000.0));
    bool seen = tags_->waitFresh(
        ik_reference_frame_, frame, tf, detect_timeout,
        std::chrono::milliseconds(200), "container detect " + frame);
    if (!seen && container_search_lateral_) {
        // Varredura lateral: o container pode estar fora do quadro de
        // pegar_obj (ou cortado na borda, que o detector rejeita).
        const auto search_timeout = std::chrono::milliseconds(
            static_cast<int>(std::max(0.5, container_search_timeout_sec_) * 1000.0));
        for (const char * pose : {"tag_direita", "tag_esquerda"}) {
            publishStage(goal_handle, "container_search");
            RCLCPP_INFO(
                get_logger(), "[CONTAINER] %s nao visto de pegar_obj — olhando de %s.",
                frame.c_str(), pose);
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget(pose);
            container_arm_moved_ = true;
            if (!motion_->planAndExecute(arm, std::string("container search ") + pose)) {
                return StackOutcome::kMoveFailed;
            }
            if (!sleepInterruptibly(std::chrono::milliseconds(800))) {
                return StackOutcome::kMoveFailed;
            }
            if (tags_->waitFresh(
                    ik_reference_frame_, frame, tf, search_timeout,
                    std::chrono::milliseconds(200), std::string("container search ") + pose))
            {
                seen = true;
                break;
            }
        }
    }
    if (!seen) {
        return StackOutcome::kBaseNotSeen;
    }
    RCLCPP_INFO(
        get_logger(), "[CONTAINER] %s <- %s: x=%.4f y=%.4f z=%.4f",
        ik_reference_frame_.c_str(), frame.c_str(),
        tf.transform.translation.x, tf.transform.translation.y,
        tf.transform.translation.z);

    // Pre-alinhamento lateral (mesmo do empilhamento / place por TF).
    constexpr double kTagXNearZero = 0.1;
    if (std::abs(tf.transform.translation.x) > kTagXNearZero) {
        publishStage(goal_handle, "container_pre_approach");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(
            tf.transform.translation.x > 0.0 ? "tag_direita" : "tag_esquerda");
        container_arm_moved_ = true;
        if (!motion_->planAndExecute(arm, "container go tag_lateral")) {
            return StackOutcome::kMoveFailed;
        }
        if (!sleepInterruptibly(std::chrono::milliseconds(1000))) {
            return StackOutcome::kMoveFailed;
        }
        if (!tags_->waitFresh(
                ik_reference_frame_, frame, tf,
                std::chrono::milliseconds(3000), std::chrono::milliseconds(200),
                "container final " + frame))
        {
            return StackOutcome::kBaseNotSeen;
        }
    }
    }  // deteccao (nao preseen)

    if (tf.transform.translation.y < 0.10) {
        RCLCPP_WARN(
            get_logger(),
            "[CONTAINER] %s em y=%.3f (atras/sob o braco) — nao uso.",
            frame.c_str(), tf.transform.translation.y);
        return StackOutcome::kBaseNotSeen;
    }

    // Cota: o plano da borda vem da FK da mesa (autoridade); o z do TF e'
    // so conferencia (o detector ray-casta no plano que publicamos).
    double plane_z = tf.transform.translation.z;
    if (container_plane_z_) {
        if (std::abs(tf.transform.translation.z - *container_plane_z_) > 0.05) {
            RCLCPP_WARN(
                get_logger(),
                "[CONTAINER] z do frame (%.3f) difere do plano da borda (%.3f) em "
                "mais de 5 cm — usando o plano da FK.",
                tf.transform.translation.z, *container_plane_z_);
        }
        plane_z = *container_plane_z_;
    }
    Eigen::Vector3d target(
        tf.transform.translation.x,
        tf.transform.translation.y,
        plane_z + cube_height_m_ + container_drop_clearance_m_);
    const double frame_yaw = manip_task_execution::projectedFrameYaw(
        Eigen::Quaterniond(
            tf.transform.rotation.w, tf.transform.rotation.x,
            tf.transform.rotation.y, tf.transform.rotation.z)
        .toRotationMatrix());
    // Varios blocos no MESMO container (pedido do operador 25/08): soltar
    // sempre no centro empilha o 2o em cima do 1o (e a garra o re-pega ao
    // fechar). Cada bloco vai para o candidato mais LONGE dos que a
    // memoria de slots diz que ja soltamos neste container.
    double empilha_extra_z = 0.0;
    const std::vector<Eigen::Vector2d> slot_cands =
        containerSlotCandidates(goal_handle, frame, frame_yaw, target, &empilha_extra_z);
    target.z() += empilha_extra_z;
    const double mesa_extra_z = containerZExtraForTable(table_pose);
    target.z() += mesa_extra_z;

    const std::vector<double> tilts = manip_task_execution::tiltLadderRad(container_tilt_ladder_deg_);
    // Pose de recuo VERTICAL (stack_pre_lift_m acima) resolvida junto, na
    // mesma inclinacao: se a chegada reprovar, sobe por ela antes de
    // qualquer plano em juntas para pegar_obj (revisao 25/08).
    Eigen::Vector3d target_lift = target + Eigen::Vector3d(0.0, 0.0, stack_pre_lift_m_);
    std::array<double, 5> q{};
    std::array<double, 5> q_lift{};
    bool solved = false;
    double tilt_used = 0.0;
    for (std::size_t ci = 0; ci < slot_cands.size() && !solved; ++ci) {
        target.x() = slot_cands[ci].x();
        target.y() = slot_cands[ci].y();
        target_lift = target + Eigen::Vector3d(0.0, 0.0, stack_pre_lift_m_);
        for (const double tilt : tilts) {
            if (manip_task_execution::solveIk(target, tilt, 0.0, q) &&
                manip_task_execution::solveIk(target_lift, tilt, 0.0, q_lift))
            {
                solved = true;
                tilt_used = tilt;
                break;
            }
        }
        if (!solved) {
            RCLCPP_WARN(
                get_logger(),
                "[CONTAINER] candidato %zu/%zu [%.3f %.3f] sem IK — tentando o proximo.",
                ci + 1, slot_cands.size(), target.x(), target.y());
        } else if (ci > 0) {
            RCLCPP_WARN(
                get_logger(),
                "[CONTAINER] usando o candidato %zu/%zu [%.3f %.3f] (preferido sem IK).",
                ci + 1, slot_cands.size(), target.x(), target.y());
        }
    }
    if (!solved) {
        // Container VISTO, sem IK em nenhum candidato x inclinacao, braco
        // ainda longe dele: fora de alcance (fila de alcance, 2026-08-28).
        // Guarda os candidatos como alvos 3D (ordem de preferencia
        // preservada) para a busca de deslocamento da base; o chamador
        // decide entre sair cedo e o fallback da mesa.
        RCLCPP_ERROR(
            get_logger(),
            "[CONTAINER] IK propria nao achou solucao (com recuo) em nenhum candidato perto de [%.3f %.3f %.3f] em %s — fora de alcance.",
            target.x(), target.y(), target.z(), ik_reference_frame_.c_str());
        last_unreachable_targets_.clear();
        for (const auto & cand : slot_cands) {
            last_unreachable_targets_.emplace_back(cand.x(), cand.y(), target.z());
        }
        return StackOutcome::kUnreachable;
    }
    // Linha dos dedos ao longo do lado LONGO do container (X do frame).
    q[4] = manip_task_execution::computeWristForTagYaw(frame_yaw, q[0], tilt_used);
    q_lift[4] = q[4];
    RCLCPP_INFO(
        get_logger(),
        "[CONTAINER] alvo [%.3f %.3f %.3f] (borda %.3f + cubo %.3f + folga %.3f + "
        "empilha %.3f + mesa %.3f), ferramenta a %.0f graus, yaw %.3f -> j [%.3f %.3f %.3f %.3f %.3f]",
        target.x(), target.y(), target.z(), plane_z, cube_height_m_,
        container_drop_clearance_m_, empilha_extra_z, mesa_extra_z,
        tilt_used * 180.0 / M_PI, frame_yaw,
        q[0], q[1], q[2], q[3], q[4]);

    if (dry_run) {
        container_preseen_ = PreseenStackBase{frame, tf};
        RCLCPP_INFO(
            get_logger(),
            "[CONTAINER] %s visto de garra vazia em [%.3f %.3f %.3f] e com IK — agora pego o bloco.",
            frame.c_str(), tf.transform.translation.x, tf.transform.translation.y,
            tf.transform.translation.z);
        return StackOutcome::kOk;
    }
    publishStage(goal_handle, "container_approach");
    container_arm_moved_ = true;
    // Pedido do operador (25/08): so' descer depois que as outras juntas
    // estao certas. 1) base e punho (j1, j4, j5) com o braco na altura
    // atual; 2) j2+j3 ate' a pose de ELEVACAO (mesmo x,y, +stack_pre_lift_m
    // acima do alvo); 3) descida vertical curta ate' o alvo.
    if (!motion_->moveJointsLast(arm, q_lift, {1, 2}, "container above " + frame)) {
        return StackOutcome::kMoveFailed;
    }
    if (!motion_->moveToJoints(arm, q, "container descend " + frame)) {
        return StackOutcome::kMoveFailed;
    }

    Eigen::Vector3d actual = target;
    const double err = tcpErrorByFk(arm, target, &actual);
    // XY decide se o bloco cai dentro; Z so' muda a altura da queda — e o
    // braco estendido afunda ~2,5 cm sistematicamente (medido 25/08), por
    // isso tolerancia propria.
    const double err_xy = (err < 0.0) ? -1.0 : std::hypot(actual.x() - target.x(), actual.y() - target.y());
    const double err_z = (err < 0.0) ? 0.0 : std::abs(actual.z() - target.z());
    if (err < 0.0 || err_xy > container_arrival_tolerance_m_ || err_z > container_arrival_z_tolerance_m_) {
        RCLCPP_WARN(
            get_logger(),
            "[CONTAINER] chegada %s (tolerancia xy %.1f cm, z %.1f cm) — nao solto no container; "
            "subindo antes do fallback.",
            err < 0.0 ? "sem joint_states para conferir"
                      : (std::to_string(err_xy * 100.0).substr(0, 4) + " cm em xy, " +
                         std::to_string(err_z * 100.0).substr(0, 4) + " cm em z").c_str(),
            container_arrival_tolerance_m_ * 100.0, container_arrival_z_tolerance_m_ * 100.0);
        (void)motion_->moveToJoints(arm, q_lift, "container back up (arrival)");
        return StackOutcome::kNoIk;
    }

    last_slot_decision_ = SlotDecision{frame, table_pose, target, 0.0, std::nullopt};
    stack_lift_q_ = q_lift;            // saida: sobe na vertical antes de recolher
    container_exit_pending_ = true;    // ... com a garra FECHADA (pedido do operador 25/08)
    RCLCPP_INFO(
        get_logger(),
        "[CONTAINER] em posicao sobre o container %s (erro FK %.1f cm: dx %+.1f dy %+.1f dz %+.1f cm) — soltando.",
        cor.c_str(), err * 100.0, (actual.x() - target.x()) * 100.0,
        (actual.y() - target.y()) * 100.0, (actual.z() - target.z()) * 100.0);
    return StackOutcome::kOk;
}
