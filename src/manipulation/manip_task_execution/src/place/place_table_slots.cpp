// Escolha de slot por camera na mesa comum (2026-08-21; de volta em
// 2026-12-02 a pedido do operador: sem entrega pela superficie, o place
// escolhe pela camera entre MesaX / MesaX.N, e nao vai direto a pose fixa).
// Fica de fora o que o launch deixava desligado: XY livre e olhar a mesa de
// garra vazia.
#include "place_action_server.hpp"

/// Poses nomeadas MesaX / MesaX.N do SRDF com a FK do TCP. Vazio (com
/// `error`) se nao houver a central e pelo menos mais uma.
std::vector<PlaceActionServer::TableSlotCandidate> PlaceActionServer::enumerateTableSlots(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & base,
    std::string * error) const
{
    static const std::array<const char *, 5> kJoints{
        "manip_joint1", "manip_joint2", "manip_joint3", "manip_joint4", "manip_joint5"};

    std::vector<TableSlotCandidate> out;
    for (const std::string & name : arm->getNamedTargets()) {
        bool belongs = (name == base);
        if (!belongs && name.size() > base.size() + 1 &&
            name.compare(0, base.size(), base) == 0 && name[base.size()] == '.')
        {
            belongs = std::all_of(
                name.begin() + static_cast<long>(base.size()) + 1, name.end(),
                [](unsigned char c) {return std::isdigit(c) != 0;});
        }
        if (!belongs) {
            continue;
        }
        if (std::find(slot_excluded_poses_.begin(), slot_excluded_poses_.end(), name) !=
            slot_excluded_poses_.end())
        {
            RCLCPP_WARN(get_logger(), "[SLOT] %s excluida por parametro.", name.c_str());
            continue;
        }

        const std::map<std::string, double> jv = arm->getNamedTargetValues(name);
        TableSlotCandidate c;
        c.name = name;
        c.is_center = (name == base);
        bool complete = true;
        for (std::size_t i = 0; i < kJoints.size(); ++i) {
            const auto it = jv.find(kJoints[i]);
            if (it == jv.end()) {
                complete = false;
                break;
            }
            c.q[i] = it->second;
        }
        if (!complete) {
            RCLCPP_WARN(
                get_logger(), "[SLOT] %s sem as 5 juntas no SRDF — ignorada.", name.c_str());
            continue;
        }

        Eigen::Matrix3d rot;
        manip_task_execution::forwardKinematics(
            c.q, manip_task_execution::ArmModel{}, c.p, rot);

        const double azimuth = std::atan2(c.p.y(), c.p.x());
        const double dq1 = manip_task_execution::wrapAngle(c.q[0] - azimuth);
        if (c.q[2] < 0.0 || std::abs(dq1) > M_PI / 2.0) {
            RCLCPP_WARN(
                get_logger(),
                "[SLOT] %s e da familia 'de costas' (q1-azimute=%.0f graus, q3=%.3f) — "
                "ignorada (regravar a pose no SRDF).",
                name.c_str(), dq1 * 180.0 / M_PI, c.q[2]);
            continue;
        }
        out.push_back(c);
    }

    // Centro primeiro (desempate), depois ordem alfabetica estavel.
    std::stable_sort(
        out.begin(), out.end(),
        [](const TableSlotCandidate & a, const TableSlotCandidate & b) {
            if (a.is_center != b.is_center) {return a.is_center;}
            return a.name < b.name;
        });

    const bool has_center = !out.empty() && out.front().is_center;
    if (!has_center || out.size() < 2) {
        if (error) {
            *error = "mesa '" + base + "': " + std::to_string(out.size()) +
                " pose(s) valida(s)" + (has_center ? "" : ", sem a pose central");
        }
        return {};
    }
    return out;
}

double PlaceActionServer::marginAt(
    const Eigen::Vector3d & p,
    const std::map<std::string, TableObstacle> & obstacles) const
{
    double margin = slot_margin_cap_m_;
    for (const auto & kv : obstacles) {
        const double d = std::hypot(p.x() - kv.second.p.x(), p.y() - kv.second.p.y());
        margin = std::min(margin, d - kv.second.clearance);
    }
    return margin;
}

/// Indice do melhor candidato (maior margem); empate dentro de epsilon fica
/// com quem vem antes na lista (centro primeiro). `skip` exclui um indice.
int PlaceActionServer::bestCandidate(const std::vector<TableSlotCandidate> & c, int skip) const
{
    int best = -1;
    for (int i = 0; i < static_cast<int>(c.size()); ++i) {
        if (i == skip) {continue;}
        if (best < 0 || c[static_cast<std::size_t>(i)].margin >
            c[static_cast<std::size_t>(best)].margin + slot_tie_epsilon_m_)
        {
            best = i;
        }
    }
    return best;
}

/// +X do frame da base do braco = direita do robo.
std::string PlaceActionServer::sideOf(const Eigen::Vector3d & p)
{
    if (p.x() > 0.05) {return "a direita";}
    if (p.x() < -0.05) {return "a esquerda";}
    return "no centro";
}

/// Vai ao slot e confere a chegada pela FK. Fora da tolerancia: reenvia o
/// mesmo alvo uma vez; ainda fora = WARN e solta (nunca aborta com o bloco
/// na garra), a nao ser que a margem REAL tenha virado negativa. Devolve
/// false se o movimento falhou.
bool PlaceActionServer::goToNamedSlot(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const TableSlotCandidate & slot,
    const std::map<std::string, TableObstacle> & obstacles,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    publishStage(goal_handle, "going_table_slot");
    if (!motion_->moveJointsLast(arm, slot.q, {1}, "go slot " + slot.name)) {
        return false;
    }

    publishStage(goal_handle, "verifying_slot_arrival");
    Eigen::Vector3d actual = slot.p;
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!sleepInterruptibly(std::chrono::milliseconds(300))) {
            return false;
        }
        const double err = tcpErrorByFk(arm, slot.p, &actual);
        if (err < 0.0) {
            if (attempt == 0) {
                RCLCPP_WARN(
                    get_logger(), "[SLOT] sem joint_states para conferir a chegada em %s — "
                    "tentando de novo.", slot.name.c_str());
                continue;
            }
            RCLCPP_ERROR(
                get_logger(), "[SLOT] sem joint_states em %s — soltando SEM conferir a chegada.",
                slot.name.c_str());
            return true;
        }
        RCLCPP_INFO(
            get_logger(),
            "[SLOT] %s: ponta em [%.3f %.3f %.3f], alvo [%.3f %.3f %.3f], erro %.1f cm (max %.1f)",
            slot.name.c_str(), actual.x(), actual.y(), actual.z(),
            slot.p.x(), slot.p.y(), slot.p.z(), err * 100.0, slot_named_pose_error_m_ * 100.0);
        if (err <= slot_named_pose_error_m_) {
            return true;
        }
        if (attempt == 0) {
            RCLCPP_WARN(
                get_logger(), "[SLOT] fora da tolerancia — reenviando %s uma vez.",
                slot.name.c_str());
            publishStage(goal_handle, "going_table_slot_retry");
            arm->setStartStateToCurrentState();
            arm->setNamedTarget(slot.name);
            if (!motion_->planAndExecute(arm, "re-go slot " + slot.name)) {
                return false;
            }
        }
    }
    const double real_margin = marginAt(actual, obstacles);
    if (slot.margin >= 0.0 && real_margin < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "[SLOT] %s: ponta parou com margem real %+.1f cm (< 0) — nao solto aqui.",
            slot.name.c_str(), real_margin * 100.0);
        return false;
    }
    RCLCPP_WARN(
        get_logger(),
        "[SLOT] %s ainda fora da tolerancia apos reenvio (margem real %+.1f cm) — soltando "
        "assim mesmo.", slot.name.c_str(), real_margin * 100.0);
    return true;
}

/// Mesa comum: olha a mesa, pontua MesaX / MesaX.N pela distancia as tags
/// vistas (e a memoria da estacao) e vai a melhor; se falhar, sobe a
/// pegar_obj e tenta a 2a. Devolve false so em falha de movimento com o
/// bloco na garra, cancelamento ou recusa por sobreposicao.
bool PlaceActionServer::placeWithSlotSelection(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & table_pose,
    const std::string & ws,
    const std::string & carried_tag,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    std::string enum_error;
    std::vector<TableSlotCandidate> candidates = enumerateTableSlots(arm, table_pose, &enum_error);
    if (candidates.empty()) {
        RCLCPP_WARN(
            get_logger(), "[SLOT] %s — caindo na pose unica '%s'.",
            enum_error.c_str(), table_pose.c_str());
        std::array<double, 5> q{};
        if (manip_task_execution::ArmMotion::namedPoseJoints(arm, table_pose, q)) {
            return motion_->moveJointsLast(arm, q, {1}, "go " + table_pose);
        }
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(table_pose);
        return motion_->planAndExecute(arm, "go " + table_pose);
    }
    for (const auto & c : candidates) {
        RCLCPP_INFO(
            get_logger(), "[SLOT] candidato %-10s %s x=%+.3f y=%.3f z=%+.3f (%s)",
            c.name.c_str(), c.is_center ? "[centro]" : "        ",
            c.p.x(), c.p.y(), c.p.z(), sideOf(c.p).c_str());
    }

    // 1) Olhar a mesa + memoria da estacao.
    publishStage(goal_handle, "observing_table");
    std::map<std::string, TableObstacle> obstacles;
    if (!observeTableObstacles(
            carried_tag, candidates.front().p, pegar_obj_arrival_time_, obstacles))
    {
        return false;  // cancelado
    }
    addMemoryObstacles(ws, carried_tag, obstacles);

    // 2) Pontuar.
    publishStage(goal_handle, "selecting_slot");
    for (const auto & kv : obstacles) {
        const auto & ob = kv.second;
        RCLCPP_INFO(
            get_logger(),
            "[SLOT] obstaculo %-24s x=%+.3f y=%.3f z=%+.3f idade=%.1fs folga=%.2f (%s)",
            ob.frame.c_str(), ob.p.x(), ob.p.y(), ob.p.z(), ob.age_sec,
            ob.clearance, ob.origin.c_str());
    }
    for (auto & c : candidates) {
        c.margin = marginAt(c.p, obstacles);
    }
    const int best_i = bestCandidate(candidates);
    const int second_i = bestCandidate(candidates, best_i);
    const TableSlotCandidate & best = candidates[static_cast<std::size_t>(best_i)];
    for (const auto & c : candidates) {
        RCLCPP_INFO(
            get_logger(), "[SLOT] margem %-10s %+.1f cm%s",
            c.name.c_str(), c.margin * 100.0, (&c == &best) ? "  <-- escolhida" : "");
    }

    // 3) Melhor slot; se falhar, sobe a pegar_obj e tenta o 2o.
    if (tryPlaceAtSlot(arm, best, obstacles, table_pose, goal_handle)) {
        return true;
    }
    if (cancellationRequested() || last_place_failure_reason_ == "sem_espaco_na_mesa" ||
        second_i < 0)
    {
        return false;
    }
    const TableSlotCandidate & second = candidates[static_cast<std::size_t>(second_i)];
    RCLCPP_WARN(
        get_logger(), "[SLOT] falhou em %s — subindo a pegar_obj e tentando %s (margem %+.1f cm).",
        best.name.c_str(), second.name.c_str(), second.margin * 100.0);
    publishStage(goal_handle, "recovering_pegar_obj");
    arm->setStartStateToCurrentState();
    arm->setEndEffectorLink("tcp");
    arm->setNamedTarget("pegar_obj");
    if (!motion_->planAndExecute(arm, "recover pegar_obj before 2nd slot")) {
        return false;
    }
    return tryPlaceAtSlot(arm, second, obstacles, table_pose, goal_handle);
}

/// Leva o bloco ao slot. Sem folga: vai ao "menos ruim" com aviso (decisao
/// do operador), a nao ser que a margem indique sobreposicao fisica e
/// slot_overlap_refuse_margin_m esteja ligado (recusa: sem_espaco_na_mesa).
bool PlaceActionServer::tryPlaceAtSlot(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const TableSlotCandidate & slot,
    const std::map<std::string, TableObstacle> & obstacles,
    const std::string & table_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    if (slot.margin < 0.0) {
        if (slot.margin < slot_overlap_refuse_margin_m_) {
            RCLCPP_ERROR(
                get_logger(),
                "[SLOT] RECUSADO: %s com margem %+.1f cm (< %+.1f) = sobreposicao fisica — "
                "nao solto.",
                slot.name.c_str(), slot.margin * 100.0, slot_overlap_refuse_margin_m_ * 100.0);
            last_place_failure_reason_ = "sem_espaco_na_mesa";
            return false;
        }
        RCLCPP_WARN(
            get_logger(),
            "[SLOT] SEM FOLGA: %s com margem %+.1f cm — entregando no ponto menos ocupado "
            "(decisao do operador).", slot.name.c_str(), slot.margin * 100.0);
    }

    if (!goToNamedSlot(arm, slot, obstacles, goal_handle)) {
        return false;
    }
    last_slot_decision_ = SlotDecision{slot.name, table_pose, slot.p, slot.margin, std::nullopt};
    return true;
}
