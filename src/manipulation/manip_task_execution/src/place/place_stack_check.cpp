// Conferencia da pilha depois de soltar: yaw dos dedos, busca lateral da
// tag, memoria dos niveis e medida de onde o cubo ficou (so' mede e grava;
// nao corrige).
#include "place_action_server.hpp"

/// Yaw atual da LINHA DOS DEDOS (eixo X do TCP projetado no plano XY da
/// base do braco), pela FK das juntas atuais. nullopt sem estado.
std::optional<double> PlaceActionServer::currentFingerYaw(
    const std::shared_ptr<MoveGroupInterface> & arm) const
{
    const auto state = arm->getCurrentState(2.0);
    if (!state) {
        return std::nullopt;
    }
    std::vector<double> jv;
    state->copyJointGroupPositions(arm->getName(), jv);
    if (jv.size() < 5) {
        return std::nullopt;
    }
    std::array<double, 5> q{};
    std::copy_n(jv.begin(), 5, q.begin());
    Eigen::Vector3d p;
    Eigen::Matrix3d rot;
    manip_task_execution::forwardKinematics(q, manip_task_execution::ArmModel{}, p, rot);
    return manip_task_execution::projectedFrameYaw(rot);
}

/// Punho que alinha as FACES do cubo carregado ao yaw da tag alvo. Com
/// stack_align_yaw e o yaw atual dos dedos conhecido, escolhe o multiplo
/// de 90 graus mais proximo do punho ATUAL (nearestQuarterTurn: menor giro
/// do cubo na garra); senao computeWristForCubeYaw (menor |q5|), que e' o
/// comportamento de sempre.
double PlaceActionServer::wristForCubeYaw(
    double tag_yaw, double q1, double tilt,
    const std::optional<double> & finger_yaw_now) const
{
    if (stack_align_yaw_ && finger_yaw_now) {
        const double aligned =
            *finger_yaw_now + manip_task_execution::nearestQuarterTurn(tag_yaw, *finger_yaw_now);
        return manip_task_execution::computeWristForTagYaw(aligned, q1, tilt);
    }
    return manip_task_execution::computeWristForCubeYaw(tag_yaw, q1, tilt);
}

std::chrono::milliseconds PlaceActionServer::verifyTimeout() const
{
    return std::chrono::milliseconds(std::max(300, precision_verify_timeout_ms_));
}

/// Procura a tag de tag_direita/tag_esquerda quando nao foi vista de
/// pegar_obj (mesma varredura do container por cor). `moved` vira true
/// assim que o braco sai de pegar_obj. false tambem em cancelamento.
bool PlaceActionServer::searchTagLateral(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & frame,
    geometry_msgs::msg::TransformStamped & out_tf,
    bool & moved,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const std::string & stage_prefix)
{
    for (const char * pose : {"tag_direita", "tag_esquerda"}) {
        publishStage(goal_handle, stage_prefix + "_search");
        RCLCPP_INFO(
            get_logger(), "[%s] %s nao vista de pegar_obj - olhando de %s.",
            stage_prefix.c_str(), frame.c_str(), pose);
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(pose);
        moved = true;
        if (!motion_->planAndExecute(arm, stage_prefix + " search " + pose)) {
            return false;
        }
        const rclcpp::Time parou = this->get_clock()->now();
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
            return false;
        }
        if (stackReadBase(
                frame, out_tf, parou, stage_prefix + " search " + std::string(pose),
                verifyTimeout()))
        {
            return true;
        }
    }
    return false;
}

/// Registros da memoria de slots da WS no formato do place_precision
/// (x ja no frame atual: + deslocamento lateral acumulado da base).
std::vector<manip_task_execution::StackMemoryEntry> PlaceActionServer::stackMemoryEntries(
    const std::string & ws) const
{
    std::vector<manip_task_execution::StackMemoryEntry> out;
    if (!slot_memory_enabled_ || ws.empty()) {
        return out;
    }
    std::vector<manip_task_execution::TableSlotRecord> records;
    std::string err;
    const double now_sec = this->get_clock()->now().seconds();
    if (!container_state_store_->getTableSlotsUsed(
            ws, slot_memory_ttl_sec_, now_sec, &records, &err))
    {
        RCLCPP_WARN(
            get_logger(), "[STACK] memoria de slots ilegivel (%s) - sem memoria da pilha.",
            err.c_str());
        return out;
    }
    const double offset = base_shift_total_.load(std::memory_order_relaxed);
    for (const auto & rec : records) {
        if (rec.frame != ik_reference_frame_) {
            continue;
        }
        manip_task_execution::StackMemoryEntry e;
        e.slot = rec.slot;
        e.tag_frame = rec.tag_frame;
        e.x = rec.x + offset;
        e.y = rec.y;
        e.z = rec.z;
        out.push_back(e);
    }
    return out;
}

/// Quantos cubos ha' na cadeia 'stack:' que termina em `base_frame`
/// (0 = sem registro). Ver stackLevelFromMemory.
int PlaceActionServer::stackLevelForFrame(const std::string & ws, const std::string & base_frame) const
{
    return manip_task_execution::stackLevelFromMemory(stackMemoryEntries(ws), base_frame);
}

/// Base da pilha pela MEMORIA (2026-10-21): ultimo registro 'stack:' da WS
/// cujo tag_frame == base_frame (o cubo que nos mesmos pusemos la). O z
/// gravado e' o TOPO desse cubo = onde a tag dele esta. Sem yaw na
/// memoria: rotacao identidade (quem chama mantem o punho).
bool PlaceActionServer::stackBaseFromMemory(
    const std::string & ws,
    const std::string & base_frame,
    geometry_msgs::msg::TransformStamped & out_tf) const
{
    const auto rec = manip_task_execution::findStackMemory(stackMemoryEntries(ws), base_frame);
    if (!rec) {
        RCLCPP_WARN(
            get_logger(),
            "[STACK] base %s nao vista e sem registro 'stack:' na memoria da WS '%s'.",
            base_frame.c_str(), ws.c_str());
        return false;
    }
    out_tf = geometry_msgs::msg::TransformStamped{};
    out_tf.header.stamp = this->get_clock()->now();
    out_tf.header.frame_id = ik_reference_frame_;
    out_tf.child_frame_id = base_frame;
    out_tf.transform.translation.x = rec->x;
    out_tf.transform.translation.y = rec->y;
    out_tf.transform.translation.z = rec->z;
    out_tf.transform.rotation.w = 1.0;
    RCLCPP_WARN(
        get_logger(),
        "[STACK] base %s pela MEMORIA (%s): [%.3f %.3f %.3f] - empilhando pela memoria.",
        base_frame.c_str(), rec->slot.c_str(), rec->x, rec->y, rec->z);
    return true;
}

/// Resolve a escada de inclinacao para um ponto do TCP E a pre-pose
/// `pre_lift` acima dele (mesma inclinacao nas duas).
bool PlaceActionServer::solveLadderWithLift(
    const Eigen::Vector3d & target,
    double pre_lift,
    const std::vector<double> & ladder_deg,
    std::array<double, 5> & q_final,
    std::array<double, 5> & q_lift,
    double & tilt_out)
{
    const Eigen::Vector3d lift = target + Eigen::Vector3d(0.0, 0.0, pre_lift);
    for (const double tilt : manip_task_execution::tiltLadderRad(ladder_deg)) {
        if (manip_task_execution::solveIk(target, tilt, 0.0, q_final) &&
            manip_task_execution::solveIk(lift, tilt, 0.0, q_lift))
        {
            tilt_out = tilt;
            return true;
        }
    }
    return false;
}

/// Olha o cubo SOLTO de cima (2026-10-21): IK com o frame tcp2 como
/// ferramenta sobre `expected_top` (garra ~13 cm acima da tag - a mesma
/// distancia em que a re-deteccao do pick/pilha ja funciona), espera o
/// braco assentar e le a tag do cubo por MEDIANA (so leituras de depois
/// da parada). Sem IK para essa pose, le de onde o braco esta.
/// `extra_z` > 0 = segunda leitura de mais alto (camera mais longe dos
/// dedos abertos).
auto PlaceActionServer::observePlacedCube(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & cube_frame,
    const Eigen::Vector3d & expected_top,
    double yaw_hint,
    const std::vector<double> & ladder_deg,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
    const std::string & stage,
    double extra_z) -> CubeObservation
{
    publishStage(goal_handle, stage);
    CubeObservation obs;
    rclcpp::Time not_before = this->get_clock()->now();
    if (stack_pre_ik_tcp2_z_ > 0.0) {
        manip_task_execution::ArmModel tcp2_model{};
        tcp2_model.tcp_z = stack_pre_ik_tcp2_z_ + std::max(0.0, extra_z);
        std::array<double, 5> q{};
        bool ok = false;
        double tilt_ok = 0.0;
        for (const double tilt : manip_task_execution::tiltLadderRad(ladder_deg)) {
            if (manip_task_execution::solveIk(expected_top, tilt, 0.0, q, tcp2_model)) {
                ok = true;
                tilt_ok = tilt;
                break;
            }
        }
        if (ok) {
            q[4] = manip_task_execution::computeWristForCubeYaw(yaw_hint, q[0], tilt_ok);
            if (!motion_->moveToJoints(arm, q, "verify pose over " + cube_frame)) {
                return obs;
            }
            not_before = this->get_clock()->now();
        } else {
            RCLCPP_WARN(
                get_logger(),
                "[VERIFY] sem IK para a pose de verificacao sobre %s - lendo de onde estou.",
                cube_frame.c_str());
        }
    }
    if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
        return obs;
    }
    geometry_msgs::msg::TransformStamped tf;
    if (!stackReadBase(cube_frame, tf, not_before, "verify " + cube_frame, verifyTimeout())) {
        RCLCPP_WARN(
            get_logger(), "[VERIFY] tag %s nao vista depois de soltar (ocluida?).",
            cube_frame.c_str());
        return obs;
    }
    obs.seen = true;
    obs.p = manip_task_execution::TagPerception::position(tf);
    obs.yaw = manip_task_execution::TagPerception::yaw(tf);
    return obs;
}

// =====================================================================
// VERIFICACAO APOS SOLTAR NA PILHA / TAG DE REFERENCIA (2026-10-21).
// Chamada pelo runPlaceCycle depois de abrir a garra e subir: olha a tag
// do cubo solto de cima (observePlacedCube); (x, y) deve bater com a base
// e z com base + cubo (stack_verify_*_tolerance_m). So' mede (a re-pega,
// desligada desde 03/11, saiu na limpeza de 2026-12-02): a memoria de
// slots e' regravada com a posicao VISTA do topo (cadeia 'stack:' usada
// pela memoria da pilha e pelo nivel). Nunca reprova a entrega.
// =====================================================================
void PlaceActionServer::verifyStackedCube(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & cube_frame,
    const std::string & ws,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    using manip_task_execution::PlacementDecision;
    const PostReleaseCheck chk = *post_release_check_;
    const std::string tag = isReferenceKind(chk.kind) ? "REF" : "STACK";

    CubeObservation obs = observePlacedCube(
        arm, cube_frame, chk.expected_top, chk.yaw, stack_tilt_ladder_deg_, goal_handle,
        "stack_verifying");
    if (cancellationRequested()) {
        return;
    }
    manip_task_execution::PlacementObservation po;
    po.seen = obs.seen;
    po.fk_err_xy_m = chk.fk_err_xy_m;
    if (obs.seen) {
        po.err_xy_m = std::hypot(obs.p.x() - chk.expected_top.x(), obs.p.y() - chk.expected_top.y());
        po.err_z_m = obs.p.z() - chk.expected_top.z();
        RCLCPP_INFO(
            get_logger(),
            "[%s] cubo %s visto em [%.4f %.4f %.4f]: dxy=%.1f mm, dz=%+.1f mm (esperado topo z=%.3f; "
            "tolerancias xy %.0f mm, z %.0f mm)",
            tag.c_str(), cube_frame.c_str(), obs.p.x(), obs.p.y(), obs.p.z(),
            po.err_xy_m * 1000.0, po.err_z_m * 1000.0, chk.expected_top.z(),
            stack_verify_xy_tolerance_m_ * 1000.0, stack_verify_z_tolerance_m_ * 1000.0);
    }
    manip_task_execution::PlacementLimits lim;
    lim.xy_tol_m = stack_verify_xy_tolerance_m_;
    lim.z_tol_m = stack_verify_z_tolerance_m_;
    lim.fk_proxy_tol_m = -1.0;   // pilha: nunca re-pega as cegas
    lim.attempts_done = 1;
    lim.max_attempts = 2;
    lim.retry_unseen = false;
    const PlacementDecision decision = manip_task_execution::decidePlacement(po, lim);
    RCLCPP_INFO(
        get_logger(), "[%s] decisao da verificacao: %s", tag.c_str(),
        manip_task_execution::placementDecisionName(decision));

    Eigen::Vector3d cube_p = obs.seen ? obs.p : chk.expected_top;
    if (decision == PlacementDecision::kAcceptUnverified) {
        RCLCPP_WARN(
            get_logger(), "[%s] pilha nao verificada (tag do cubo nao vista) - memoria com o z esperado.",
            tag.c_str());
    }
    if (decision == PlacementDecision::kRetry) {
        // 2026-11-03: sem re-pega (2026-12-02: a re-pega da pilha, desligada desde
        // entao, saiu na limpeza). O z lido nao e' confiavel: memoria com o esperado.
        RCLCPP_WARN(
            get_logger(),
            "[%s] leitura fora da tolerancia (dxy=%.1f mm, dz=%+.1f mm), mas nao mexo na pilha.",
            tag.c_str(), po.err_xy_m * 1000.0, po.err_z_m * 1000.0);
        cube_p = Eigen::Vector3d(obs.p.x(), obs.p.y(), chk.expected_top.z());
    }

    // Memoria: topo VISTO (ou esperado) do cubo, para o proximo nivel.
    if (last_slot_decision_) {
        last_slot_decision_->cube_p = cube_p;
        if (slot_memory_enabled_ && !cube_frame.empty()) {
            std::size_t removed = 0;
            std::string err;
            (void)container_state_store_->removeTableSlotsForTag(cube_frame, &removed, &err);
        }
        recordSlotUsed(arm, ws, cube_frame);
    }
}
