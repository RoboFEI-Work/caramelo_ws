// Busca da tag quando ela nao esta na imagem: aponta a junta 1 para onde a
// tag foi vista por ultimo (TF guardado), passa pelas poses de observacao e
// faz uma varredura.
#include "pick_action_server.hpp"

/// 2026-08-29: a tag nao esta na imagem agora, mas o TF buffer guarda a
/// ultima pose dela (a base nao andou). Gira SO a j1 para atan2(y, x)
/// dessa pose e espera uma deteccao fresca. false = nao deu (quem chama
/// cai na varredura).
bool PickActionServer::pointJ1AtLastSeenTag(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & tag_frame,
    geometry_msgs::msg::TransformStamped & out_tf,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle,
    bool is_shelf)
{
    if (!point_j1_at_stale_tag_ || is_shelf) {
        return false;  // prateleira: pose propria, nao gira a j1 solto
    }
    geometry_msgs::msg::TransformStamped old_tf;
    try {
        // atan2(y, x) = j1 SO em manip_base_link (mesma convencao da IK custom).
        old_tf = tags_->tfBuffer()->lookupTransform(
            "manip_base_link", tag_frame, tf2::TimePointZero, tf2::durationFromSec(0.2));
    } catch (const tf2::TransformException &) {
        return false;  // nunca vista: so a varredura
    }
    // Revisao 29/08: a pose velha e' relativa a base DAQUELE instante; se a
    // base andou/girou desde entao (dock, nudge), a direcao nao vale.
    try {
        const auto then = tags_->tfBuffer()->lookupTransform("odom", "base_footprint", old_tf.header.stamp);
        const auto now_tf = tags_->tfBuffer()->lookupTransform("odom", "base_footprint", tf2::TimePointZero);
        const double moved = std::hypot(
            now_tf.transform.translation.x - then.transform.translation.x,
            now_tf.transform.translation.y - then.transform.translation.y);
        const double yaw_then = tf2::getYaw(then.transform.rotation);
        const double yaw_now = tf2::getYaw(now_tf.transform.rotation);
        double dyaw = yaw_now - yaw_then;
        while (dyaw > M_PI) {dyaw -= 2.0 * M_PI;}
        while (dyaw < -M_PI) {dyaw += 2.0 * M_PI;}
        if (moved > 0.03 || std::abs(dyaw) > 2.0 * M_PI / 180.0) {
            RCLCPP_WARN(
                this->get_logger(),
                "[%s] base andou %.0f mm / girou %.1f graus desde a ultima vista da %s — nao aponto; varredura.",
                cycle_name.c_str(), moved * 1000.0, dyaw * 180.0 / M_PI, tag_frame.c_str());
            return false;
        }
    } catch (const tf2::TransformException &) {
        // sem odom no buffer: segue com a pose velha (comportamento anterior)
    }
    const double age = (this->get_clock()->now() - rclcpp::Time(old_tf.header.stamp)).seconds();
    if (age > stale_tag_point_max_age_s_) {
        RCLCPP_WARN(
            this->get_logger(), "[%s] ultima pose da %s tem %.0f s (> %.0f) — nao aponto a j1.",
            cycle_name.c_str(), tag_frame.c_str(), age, stale_tag_point_max_age_s_);
        return false;
    }
    const double x = old_tf.transform.translation.x;
    const double y = old_tf.transform.translation.y;
    if (std::hypot(x, y) < 0.05 || y < 0.05) {
        return false;  // em cima do eixo ou atras da base: nao e mesa
    }
    const double j1_target = std::atan2(y, x);
    std::vector<double> joints = arm->getCurrentJointValues();
    if (joints.size() < 5) {
        return false;
    }
    double delta = j1_target - joints[0];
    while (delta > M_PI) {delta -= 2.0 * M_PI;}
    while (delta < -M_PI) {delta += 2.0 * M_PI;}
    if (std::abs(delta) > j1_point_max_abs_rad_) {
        RCLCPP_WARN(
            this->get_logger(), "[%s] %s exigiria girar a j1 %+.2f rad (> %.2f) — nao aponto; varredura.",
            cycle_name.c_str(), tag_frame.c_str(), delta, j1_point_max_abs_rad_);
        return false;
    }
    if (std::abs(delta) <= 0.03) {
        return false;  // ja aponta para la e a deteccao acabou de falhar: varredura
    }
    publishStage(goal_handle, "pointing_j1_at_last_seen");
    RCLCPP_INFO(
        this->get_logger(),
        "[%s] %s vista ha %.0f s em [%.3f %.3f]: aponto a j1 (%+.2f rad) e re-detecto.",
        cycle_name.c_str(), tag_frame.c_str(), age, x, y, delta);
    const double j1_center = joints[0];
    joints[0] = j1_target;
    arm->setStartStateToCurrentState();
    if (!arm->setJointValueTarget(joints) || !motion_->planAndExecute(arm, cycle_name + " point j1")) {
        RCLCPP_WARN(this->get_logger(), "[%s] nao consegui apontar a j1 — varredura.", cycle_name.c_str());
        return false;
    }
    if (tags_->waitFresh(
            "base_footprint", tag_frame, out_tf,
            std::chrono::milliseconds(1500), std::chrono::milliseconds(100),
            cycle_name + " point_j1_detect"))
    {
        return true;
    }
    // Nao viu: volta a j1 ao centro de partida para a varredura (+-0,3/+-0,6)
    // continuar centrada em pegar_obj, nao na direcao velha.
    joints[0] = j1_center;
    arm->setStartStateToCurrentState();
    if (!arm->setJointValueTarget(joints) || !motion_->planAndExecute(arm, cycle_name + " point j1 return")) {
        RCLCPP_WARN(this->get_logger(), "[%s] nao consegui voltar a j1 ao centro apos apontar.", cycle_name.c_str());
    }
    return false;
}

/// Busca da tag na mesa comum pelas poses da AMT (pick_busca_poses): olha em
/// cada uma; achou = fica ali (o alinhamento da camera parte da pose atual);
/// nao achou = volta a pegar_obj. Lista vazia = varredura da j1.
bool PickActionServer::lookPosesForTag(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & tag_frame,
    geometry_msgs::msg::TransformStamped & out_tf,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle)
{
    const auto poses = this->get_parameter("pick_busca_poses").as_string_array();
    if (poses.empty()) {
        return sweepForTag(arm, tag_frame, out_tf, cycle_name, goal_handle);
    }
    std::string onde = "pegar_obj";   // a deteccao ja' falhou na pose de partida
    int step = 0;
    for (const auto & pose : poses) {
        if (cancellationRequested()) {
            return false;
        }
        ++step;
        if (pose == onde) {
            continue;
        }
        publishStage(
            goal_handle, "buscando_tag_" + std::to_string(step) + "_de_" +
            std::to_string(poses.size()) + "_" + pose);
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        if (!arm->setNamedTarget(pose) || !motion_->planAndExecute(arm, cycle_name + " busca " + pose)) {
            RCLCPP_WARN(this->get_logger(), "[%s] busca: nao fui para %s — proxima pose.",
                cycle_name.c_str(), pose.c_str());
            continue;
        }
        onde = pose;
        if (tags_->waitFresh(
                "base_footprint", tag_frame, out_tf, std::chrono::milliseconds(900),
                std::chrono::milliseconds(100), cycle_name + " busca_detect"))
        {
            RCLCPP_INFO(this->get_logger(), "[%s] tag %s encontrada na busca, em %s.",
                cycle_name.c_str(), tag_frame.c_str(), pose.c_str());
            return true;
        }
    }
    RCLCPP_WARN(this->get_logger(), "[%s] busca: %s nao apareceu em nenhuma das %zu poses.",
        cycle_name.c_str(), tag_frame.c_str(), poses.size());
    if (onde != "pegar_obj") {
        publishStage(goal_handle, "busca_voltando");
        arm->setStartStateToCurrentState();
        arm->setNamedTarget("pegar_obj");
        if (!motion_->planAndExecute(arm, cycle_name + " busca volta pegar_obj")) {
            RCLCPP_WARN(this->get_logger(), "[%s] busca: nao voltei a pegar_obj.", cycle_name.c_str());
        }
    }
    return false;
}

// Varredura de busca da tag (2026-08-07): o robo pode docar com alguns
// cm/graus de erro e a tag cair fora do FOV da camera (visto na missao
// 3-objetos: WS1 "um pouco torta" = picks pulados sem nem ver as tags).
// Gira a junta 1 em passos alternados a partir da pose atual, re-testando
// a deteccao em cada parada. Achou -> segue o ciclo (o alinhamento XY da
// camera centraliza depois). Nao achou -> volta ao centro e falha.
bool PickActionServer::sweepForTag(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & tag_frame,
    geometry_msgs::msg::TransformStamped & out_tf,
    const std::string & cycle_name,
    const std::shared_ptr<GoalHandlePickTag> & goal_handle)
{
    const std::vector<double> offsets = {-0.30, 0.30, -0.60, 0.60};
    std::vector<double> joints = arm->getCurrentJointValues();
    if (joints.empty()) {
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] varredura abortada: sem estado atual do braco",
            cycle_name.c_str());
        return false;
    }
    const double center = joints[0];
    int step = 0;
    for (const double offset : offsets) {
        if (cancellationRequested()) {
            return false;
        }
        // Verificacao adversarial 2026-08-10: a varredura inteira rodava
        // MUDA dentro do gap do estagio detecting_tag — o operador nao via
        // nada acontecer e o watchdog de 120s do BT contava o tempo todo
        // como "sem progresso". Cada passo agora publica.
        publishStage(
            goal_handle,
            "sweeping_for_tag_" + std::to_string(++step) + "_of_" +
            std::to_string(static_cast<int>(offsets.size())));
        joints[0] = center + offset;
        arm->setJointValueTarget(joints);
        if (!motion_->planAndExecute(arm, cycle_name + " sweep")) {
            continue;  // passo invalido (limite/colisao): tenta o proximo
        }
        if (tags_->waitFresh(
                "base_footprint",
                tag_frame,
                out_tf,
                std::chrono::milliseconds(900),
                std::chrono::milliseconds(100),
                cycle_name + " sweep_detect"))
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[%s] tag %s encontrada na varredura (offset %+.2f rad)",
                cycle_name.c_str(), tag_frame.c_str(), offset);
            return true;
        }
    }
    publishStage(goal_handle, "sweep_returning_to_center");
    joints[0] = center;
    arm->setJointValueTarget(joints);
    if (!motion_->planAndExecute(arm, cycle_name + " sweep_return")) {
        // Verificacao adversarial 2026-08-10: a falha do retorno era
        // descartada — a tentativa seguinte recomecava da pose GIRADA e
        // varria o lado errado achando que estava no centro.
        RCLCPP_WARN(
            this->get_logger(),
            "[%s] varredura nao conseguiu voltar ao centro — a proxima "
            "tentativa comeca da pose girada.",
            cycle_name.c_str());
    }
    return false;
}
