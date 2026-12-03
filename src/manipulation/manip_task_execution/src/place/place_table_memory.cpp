// Mesa comum: quando a escolha de slot vale, quais tags estao na mesa agora
// (obstaculos pelo TF), a memoria dos lugares ja usados na estacao, o erro
// real da ponta pela FK e a gravacao de onde o bloco foi solto.
#include "place_action_server.hpp"

/// A escolha de slot so vale para mesa comum de uma WS_*: nunca para
/// container/tag (TF), prateleira nem para
/// um goal que ja pede um slot explicito ("Mesa15.2").
bool PlaceActionServer::slotSelectionApplies(
    const std::string & table_pose,
    const std::string & ws_raw,
    std::string * why) const
{
    const auto reject = [&](const std::string & reason) {
            if (why) {*why = reason;}
            return false;
        };
    if (!slot_selection_enabled_) {
        return reject("slot_selection_enabled=false");
    }
    if (isTfPlaceTarget(table_pose)) {
        return reject("alvo TF (container/tag)");
    }
    if (isShelfPlaceTarget(table_pose)) {
        return reject("prateleira");
    }
    if (std::find(slot_table_poses_.begin(), slot_table_poses_.end(), table_pose) ==
        slot_table_poses_.end())
    {
        return reject("table_pose '" + table_pose + "' fora de slot_table_poses");
    }
    const std::string ws = manip_task_execution::normalizedWs(ws_raw);
    if (ws.empty()) {
        return reject("goal sem 'ws' (legado)");
    }
    for (const auto & prefix : slot_selection_ws_prefixes_) {
        if (ws.rfind(manip_task_execution::normalizedWs(prefix), 0) == 0) {
            return true;
        }
    }
    return reject("ws '" + ws + "' nao e mesa comum (prefixos: WS)");
}

double PlaceActionServer::clearanceForFrame(const std::string & frame) const
{
    const bool container = frame.rfind("ct_", 0) == 0 || isContainerTarget(frame);
    return container ? slot_container_clearance_m_ : slot_min_clearance_m_;
}

/// Olha a mesa pelo TF: para cada frame conhecido, a transform mais
/// recente SEM esperar (TimePointZero, sem timeout) e so se foi vista
/// agora (tags_->maxTagAge()). Janela curta para nao depender de um unico
/// quadro. `not_before` descarta deteccoes de antes de o braco parar
/// (com 0,3 s de tolerancia: tag vista na chegada e depois ocluida pelo
/// bloco ainda vale). Devolve false so em cancelamento.
bool PlaceActionServer::observeTableObstacles(
    const std::string & carried_tag,
    const Eigen::Vector3d & center_p,
    const std::optional<rclcpp::Time> & not_before,
    std::map<std::string, TableObstacle> & out)
{
    tags_->waitForCameraStream("PLACE slot");

    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(std::max(0.1, slot_observe_dwell_sec_)));

    while (true) {
        const rclcpp::Time now = this->get_clock()->now();
        for (const std::string & frame : slot_obstacle_tag_frames_) {
            if (frame.empty() || frame == carried_tag) {
                continue;
            }
            if (!tags_->tfBuffer()->canTransform(ik_reference_frame_, frame, tf2::TimePointZero)) {
                continue;
            }
            geometry_msgs::msg::TransformStamped tf;
            try {
                tf = tags_->tfBuffer()->lookupTransform(
                    ik_reference_frame_, frame, tf2::TimePointZero);
            } catch (const tf2::TransformException &) {
                continue;
            }
            const rclcpp::Time stamp(tf.header.stamp);
            const double age = (now - stamp).seconds();
            if (age > tags_->maxTagAge() || age < manip_task_execution::TagPerception::kMinAge) {
                continue;  // tag velha no buffer = fantasma
            }
            if (not_before &&
                stamp < (*not_before - rclcpp::Duration::from_seconds(0.3)))
            {
                continue;
            }
            const Eigen::Vector3d p(
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z);
            if (std::abs(p.z() - center_p.z()) > slot_observe_max_dz_m_) {
                continue;  // prateleira, parede, outro nivel
            }
            if (p.y() < slot_observe_min_radial_m_) {
                continue;  // encostado no eixo do braco: nao e mesa
            }
            auto it = out.find(frame);
            if (it != out.end() && it->second.origin == "tf" && !(stamp > it->second.stamp)) {
                continue;
            }
            TableObstacle ob;
            ob.frame = frame;
            ob.p = p;
            ob.clearance = clearanceForFrame(frame);
            ob.origin = "tf";
            ob.age_sec = age;
            ob.stamp = stamp;
            out[frame] = ob;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        if (!sleepInterruptibly(std::chrono::milliseconds(100))) {
            return false;
        }
    }
    return true;
}

/// Slots que o proprio robo ja usou nesta estacao (yaml, sobrevive ao
/// respawn) viram obstaculos virtuais — cobre o caso da tag do 1o bloco
/// nao ser vista na 2a passada. +2 cm de folga pelo erro de re-docking.
/// 2026-10-19 (tag duplicada): a memoria e' DEDUPLICADA contra `out` —
/// a tag que o TF acabou de ver (origin "tf") vence o registro, e o
/// bloco na garra (carried_tag) nunca e' obstaculo de si mesmo.
void PlaceActionServer::addMemoryObstacles(
    const std::string & ws,
    const std::string & carried_tag,
    std::map<std::string, TableObstacle> & out) const
{
    if (!slot_memory_enabled_ || ws.empty()) {
        return;
    }
    std::vector<manip_task_execution::TableSlotRecord> records;
    std::string err;
    const double now_sec = this->get_clock()->now().seconds();
    if (!container_state_store_->getTableSlotsUsed(
            ws, slot_memory_ttl_sec_, now_sec, &records, &err))
    {
        RCLCPP_WARN(get_logger(), "[SLOT] memoria de slots ilegivel (%s) — seguindo so com a camera.", err.c_str());
        return;
    }
    std::size_t n = 0;
    // Memoria no frame da pose de docking -> x + deslocamento lateral
    // acumulado da base (fila de alcance, 2026-08-28).
    const double offset = base_shift_total_.load(std::memory_order_relaxed);
    for (const auto & rec : records) {
        if (rec.frame != ik_reference_frame_) {
            continue;
        }
        if (!carried_tag.empty() && rec.tag_frame == carried_tag) {
            continue;  // morada antiga do bloco que esta na garra
        }
        // O mesmo bloco visto agora pela camera e lembrado pela memoria
        // (posicao um pouco diferente pelo erro de re-docking) virava
        // DOIS obstaculos. A deteccao fresca vence.
        const auto seen = out.find(rec.tag_frame);
        if (seen != out.end() && seen->second.origin == "tf") {
            // DEBUG: na superficie livre isto roda uma vez por pose de
            // observacao e repetiria a cada vista.
            RCLCPP_DEBUG(
                get_logger(),
                "[SLOT] memoria: %s@%s substituida pela deteccao da camera.",
                rec.tag_frame.c_str(), rec.slot.c_str());
            continue;
        }
        // Bloco solto DENTRO de um container que a camera ve agora: a
        // folga do container ja cobre o bloco; sem isto ficavam dois
        // circulos quase coincidentes sobre o mesmo container.
        if (rec.slot.rfind("ct_", 0) == 0) {
            const auto ct = out.find(rec.slot);
            if (ct != out.end() && ct->second.origin == "tf") {
                RCLCPP_DEBUG(
                    get_logger(),
                    "[SLOT] memoria: %s@%s coberta pelo container visto pela camera.",
                    rec.tag_frame.c_str(), rec.slot.c_str());
                continue;
            }
        }
        const std::string key = "memoria:" + rec.tag_frame + "@" + rec.slot;
        TableObstacle ob;
        ob.frame = key;
        ob.p = Eigen::Vector3d(rec.x + offset, rec.y, rec.z);
        // Slot "ct_vermelho"/"ct_azul" = bloco solto DENTRO de um container:
        // folga de container (0,13), nao a do cubo.
        ob.clearance = clearanceForFrame(
            rec.slot.rfind("ct_", 0) == 0 ? rec.slot : rec.tag_frame) + 0.02;
        ob.origin = "memoria";
        ob.age_sec = now_sec - rec.stamp_sec;
        out[key] = ob;
        ++n;
    }
    if (n > 0) {
        // Throttle: a superficie livre chama isto a cada pose de observacao.
        RCLCPP_INFO_THROTTLE(
            get_logger(), *this->get_clock(), 2000,
            "[SLOT] %zu slot(s) ja usado(s) em %s entraram como obstaculo.", n, ws.c_str());
    }
}

/// Onde a ponta realmente parou, pela FK das juntas atuais (mesmo modelo
/// da IK; nao depende do TF tcp da Pi). Devolve o erro 3D ou -1 sem estado.
double PlaceActionServer::tcpErrorByFk(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const Eigen::Vector3d & target,
    Eigen::Vector3d * actual) const
{
    // getCurrentState espera ate 2 s por um joint_states fresco (mesma
    // espera do moveToJointTarget); sem estado, devolve -1 e o chamador
    // decide (sempre com log) o que fazer.
    const auto state = arm->getCurrentState(2.0);
    if (!state) {
        return -1.0;
    }
    std::vector<double> jv;
    state->copyJointGroupPositions(arm->getName(), jv);
    if (jv.size() < 5) {
        return -1.0;
    }
    std::array<double, 5> q{};
    std::copy_n(jv.begin(), 5, q.begin());
    Eigen::Vector3d p;
    Eigen::Matrix3d rot;
    manip_task_execution::forwardKinematics(q, manip_task_execution::ArmModel{}, p, rot);
    if (actual) {*actual = p;}
    return (p - target).norm();
}

/// Grava na memoria onde o bloco foi solto (posicao FK real da ponta).
void PlaceActionServer::recordSlotUsed(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & ws,
    const std::string & carried_tag)
{
    if (!last_slot_decision_ || !slot_memory_enabled_ || ws.empty()) {
        return;
    }
    Eigen::Vector3d actual = last_slot_decision_->p;
    if (last_slot_decision_->cube_p) {
        actual = *last_slot_decision_->cube_p;   // posicao do cubo (precisao/pilha)
    } else {
        (void)tcpErrorByFk(arm, last_slot_decision_->p, &actual);
    }

    // Grava no frame da pose de docking: desconta o deslocamento lateral
    // acumulado da base (fila de alcance, 2026-08-28), para a leitura
    // (x + offset) bater mesmo depois de outro nudge ou de re-docking.
    const double offset = base_shift_total_.load(std::memory_order_relaxed);

    manip_task_execution::TableSlotRecord rec;
    rec.slot = last_slot_decision_->slot;
    rec.table_pose = last_slot_decision_->table_pose;
    rec.tag_frame = carried_tag;
    rec.frame = ik_reference_frame_;
    rec.x = actual.x() - offset;
    rec.y = actual.y();
    rec.z = actual.z();
    rec.stamp_sec = this->get_clock()->now().seconds();
    std::string err;
    if (!container_state_store_->addTableSlotUsed(ws, rec, &err)) {
        RCLCPP_WARN(get_logger(), "[SLOT] nao gravei a memoria de slot (%s) — entrega segue valida.", err.c_str());
        return;
    }
    RCLCPP_INFO(
        get_logger(),
        "[SLOT] memoria: %s usou %s em [%+.3f %.3f %+.3f] (%s; x real %+.3f, "
        "offset da base %+.3f)",
        ws.c_str(), rec.slot.c_str(), rec.x, rec.y, rec.z, carried_tag.c_str(),
        actual.x(), offset);
}
