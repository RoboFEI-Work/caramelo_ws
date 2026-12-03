// Place na SUPERFICIE LIVRE da mesa: observa o tampo, le o mapa top-down do
// workstation_surface_node, pede um ponto livre ao surface_place_planner
// (regras do rulebook), valida pela IK propria e desce. A frente da mesa
// medida pelo LiDAR confere a vista pela camera. Tambem a altura do alvo por
// mesa.
#include "place_action_server.hpp"

/// 2026-11-26: o mesmo para o place no TAMPO (superficie livre).
/// Cota do tampo (frame do IK) para o place na superficie: a MEDIDA no
/// docking quando existe e e' plausivel; senao a pose ensinada (+ a correcao
/// por mesa surface_z_extra_*, que so' existe para compensar a pose).
/// Devolve o alvo do TCP (tampo + cubo + folga + extra) e loga a origem.
double PlaceActionServer::surfaceTargetZ(double tabletop_pose, const std::string & table_pose, double * tampo_out)
{
    *tampo_out = tabletop_pose;
    const double base = cube_height_m_ + surface_drop_clearance_m_;
    const double h = measured_table_h_.load();
    if (this->get_parameter("surface_usar_altura_medida").as_bool() && std::isfinite(h)) {
        const std::string floor_frame = this->get_parameter("surface_floor_frame").as_string();
        try {
            // Chao = origem do base_footprint; z dele no frame do IK (URDF).
            const auto tf = tags_->tfBuffer()->lookupTransform(
                ik_reference_frame_, floor_frame, tf2::TimePointZero, tf2::durationFromSec(0.5));
            const double tampo = tf.transform.translation.z + h;
            const double max_diff = this->get_parameter("surface_altura_medida_max_diff_m").as_double();
            const double extra = this->get_parameter("surface_altura_medida_extra_m").as_double();
            if (std::abs(tampo - tabletop_pose) <= max_diff) {
                RCLCPP_INFO(
                    get_logger(),
                    "[SUPERFICIE] altura do tampo MEDIDA no docking: %.3f m do chao -> z=%.3f "
                    "(pose '%s' dizia %.3f, diferenca %+.1f mm); alvo = tampo + cubo + folga + %.0f mm.",
                    h, tampo, table_pose.c_str(), tabletop_pose, (tampo - tabletop_pose) * 1000.0,
                    extra * 1000.0);
                *tampo_out = tampo;
                return tampo + base + extra;
            }
            RCLCPP_WARN(
                get_logger(),
                "[SUPERFICIE] altura medida (z=%.3f, %.3f m do chao) a %.0f mm da pose '%s' (z=%.3f), "
                "acima de %.0f mm - uso a pose.",
                tampo, h, (tampo - tabletop_pose) * 1000.0, table_pose.c_str(), tabletop_pose,
                max_diff * 1000.0);
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN(
                get_logger(), "[SUPERFICIE] sem TF %s<-%s (%s) - uso a pose.",
                ik_reference_frame_.c_str(), floor_frame.c_str(), ex.what());
        }
    } else {
        RCLCPP_INFO(
            get_logger(), "[SUPERFICIE] sem altura medida neste docking - tampo pela pose '%s' (z=%.3f).",
            table_pose.c_str(), tabletop_pose);
    }
    return tabletop_pose + base + surfaceZExtraForTable(table_pose);
}

double PlaceActionServer::surfaceZExtraForTable(const std::string & table_pose)
{
    return zExtraForTable(
        table_pose, "surface_z_extra_mesas", "surface_z_extra_m", "SUPERFICIE");
}

double PlaceActionServer::zExtraForTable(
    const std::string & table_pose, const std::string & mesas_param,
    const std::string & extras_param, const char * log_tag)
{
    const auto mesas = this->get_parameter(mesas_param).as_string_array();
    const auto extras = this->get_parameter(extras_param).as_double_array();
    double extra = 0.0;
    std::size_t best_len = 0;
    for (std::size_t i = 0; i < mesas.size() && i < extras.size(); ++i) {
        const std::string & m = mesas[i];
        if (m.empty() || table_pose.rfind(m, 0) != 0 || m.size() <= best_len) {
            continue;
        }
        // "Mesa1" nao pode casar "Mesa15": depois do prefixo so' fim ou '.'.
        if (table_pose.size() > m.size() && table_pose[m.size()] != '.') {
            continue;
        }
        best_len = m.size();
        extra = extras[i];
    }
    if (best_len > 0) {
        RCLCPP_INFO(
            get_logger(), "[%s] correcao de altura da mesa %s: %+.3f m.",
            log_tag, table_pose.c_str(), extra);
    }
    return extra;
}

std::string PlaceActionServer::surfaceFailReason(SurfaceOutcome out)
{
    switch (out) {
        case SurfaceOutcome::kOk: return "";
        case SurfaceOutcome::kNotAvailable: return "superficie_indisponivel";
        case SurfaceOutcome::kTableNotSeen: return "mesa_nao_vista";
        case SurfaceOutcome::kNoSpace: return "sem_espaco_na_mesa";
        case SurfaceOutcome::kUnreachable: return "alvo_fora_de_alcance";
        case SurfaceOutcome::kMoveFailed: return "superficie_falhou";
        case SurfaceOutcome::kArrivalFailed: return "chegada_fora_da_tolerancia";
    }
    return "superficie_falhou";
}

void PlaceActionServer::publishSurfaceObserve(bool on)
{
    if (!surface_observe_pub_) {
        return;
    }
    std_msgs::msg::Bool msg;
    msg.data = on;
    surface_observe_pub_->publish(msg);
}

void PlaceActionServer::publishTablePlaneZ(double tabletop_z)
{
    if (!table_plane_z_pub_) {
        return;
    }
    std_msgs::msg::Float64 msg;
    msg.data = tabletop_z;
    table_plane_z_pub_->publish(msg);
}

nav_msgs::msg::OccupancyGrid::ConstSharedPtr PlaceActionServer::latestSurfaceGrid(std::uint64_t * count)
{
    std::lock_guard<std::mutex> lock(surface_mutex_);
    if (count) {*count = surface_grid_count_;}
    return latest_surface_grid_;
}

nav_msgs::msg::OccupancyGrid::ConstSharedPtr PlaceActionServer::latestSurfaceGridColor()
{
    std::lock_guard<std::mutex> lock(surface_mutex_);
    return latest_surface_grid_color_;
}

/// Espera `min_frames` grades novas (contador) cuja estampa seja posterior
/// a `not_before` (braco parado). false em timeout/cancel (quem chama
/// decide; a grade que houver ainda e' usada).
bool PlaceActionServer::waitForSurfaceFrames(
    const rclcpp::Time & not_before, std::uint64_t count_at_start, int min_frames,
    double timeout_sec)
{
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(std::max(0.2, timeout_sec)));
    while (std::chrono::steady_clock::now() < deadline) {
        std::uint64_t count = 0;
        const auto grid = latestSurfaceGrid(&count);
        if (grid && count >= count_at_start + static_cast<std::uint64_t>(std::max(1, min_frames))) {
            const rclcpp::Time stamp(grid->header.stamp, not_before.get_clock_type());
            if (stamp >= not_before - rclcpp::Duration::from_seconds(0.3)) {
                return true;
            }
        }
        if (!sleepInterruptibly(std::chrono::milliseconds(100))) {
            return false;
        }
    }
    return false;
}

manip_task_execution::SurfaceGrid PlaceActionServer::toSurfaceGrid(const nav_msgs::msg::OccupancyGrid & msg)
{
    return manip_task_execution::makeSurfaceGrid(
        msg.info.origin.position.x, msg.info.origin.position.y, msg.info.resolution,
        static_cast<int>(msg.info.width), static_cast<int>(msg.info.height), msg.data);
}

/// Raio FISICO (m) de um obstaculo de TF/memoria para o planejador: cubo
/// (meia diagonal) ou container (meia diagonal de 170 x 105 mm);
/// memoria ganha +1 cm pelo erro de re-docking.
double PlaceActionServer::surfaceObstacleRadius(const TableObstacle & ob) const
{
    const bool container =
        ob.frame.rfind("ct_", 0) == 0 || ob.frame.find("@ct_") != std::string::npos ||
        isContainerTarget(ob.frame);
    double r = container ? 0.10 : surface_footprint_radius_m_;
    if (ob.origin == "memoria") {
        r += 0.01;
    }
    return r;
}

/// Pontos do ultimo /scan em manip_base_link (x, y). Vazio sem scan/TF.
std::vector<std::pair<double, double>> PlaceActionServer::lidarPointsInArmFrame()
{
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    {
        std::lock_guard<std::mutex> lock(surface_mutex_);
        scan = latest_scan_;
    }
    std::vector<std::pair<double, double>> out;
    if (!scan) {
        RCLCPP_INFO(get_logger(), "[SUPERFICIE] LiDAR: sem /scan recebido (bancada/mock?) — sigo sem ele.");
        return out;
    }
    const double age = (this->get_clock()->now() - rclcpp::Time(scan->header.stamp)).seconds();
    if (age > 2.0) {
        RCLCPP_WARN(get_logger(), "[SUPERFICIE] LiDAR: scan com %.1f s de idade — ignorado.", age);
        return out;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
        tf = tags_->tfBuffer()->lookupTransform(ik_reference_frame_, scan->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(get_logger(), "[SUPERFICIE] LiDAR: sem TF %s <- %s (%s).",
            ik_reference_frame_.c_str(), scan->header.frame_id.c_str(), ex.what());
        return out;
    }
    const Eigen::Quaterniond q(
        tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y,
        tf.transform.rotation.z);
    const Eigen::Matrix3d R = q.toRotationMatrix();
    const Eigen::Vector3d t(
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    out.reserve(scan->ranges.size());
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
        const float r = scan->ranges[i];
        if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max || r > 3.0f) {
            continue;
        }
        const double ang = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
        const Eigen::Vector3d p = R * Eigen::Vector3d(r * std::cos(ang), r * std::sin(ang), 0.0) + t;
        out.emplace_back(p.x(), p.y());
    }
    return out;
}

/// Frente da mesa pelo LiDAR: mediana do y dos pontos do /scan logo a
/// frente do braco (|x| <= half_width), numa janela plausivel em torno
/// do prior do docking. nullopt se nao ha pontos suficientes/coerentes.
std::optional<double> PlaceActionServer::frontFromLidar(
    const std::vector<std::pair<double, double>> & pts, double prior_y)
{
    std::vector<double> ys;
    for (const auto & p : pts) {
        if (std::abs(p.first) > surface_front_lidar_half_width_m_) {continue;}
        if (std::abs(p.second - prior_y) > surface_front_lidar_max_dev_m_) {continue;}
        ys.push_back(p.second);
    }
    if (ys.size() < 12) {
        RCLCPP_INFO(
            get_logger(), "[SUPERFICIE] LiDAR: so %zu ponto(s) perto da frente esperada (y=%.3f +- %.2f) — sem frente pelo scan.",
            ys.size(), prior_y, surface_front_lidar_max_dev_m_);
        return std::nullopt;
    }
    std::sort(ys.begin(), ys.end());
    const double med = ys[ys.size() / 2];
    std::vector<double> inl;
    for (double y : ys) {if (std::abs(y - med) <= 0.03) {inl.push_back(y);}}
    if (inl.size() < 12 || inl.size() < 0.6 * ys.size()) {
        RCLCPP_INFO(
            get_logger(), "[SUPERFICIE] LiDAR: pontos da frente dispersos (%zu/%zu a 3 cm da mediana %.3f) — sem frente pelo scan.",
            inl.size(), ys.size(), med);
        return std::nullopt;
    }
    const double y_front = inl[inl.size() / 2];
    RCLCPP_INFO(
        get_logger(), "[SUPERFICIE] LiDAR: frente da mesa em y=%.3f (%zu pts; prior docking %.3f).",
        y_front, inl.size(), prior_y);
    return y_front;
}

auto PlaceActionServer::placeWithSurfacePlanner(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & table_pose,
    const std::string & ws,
    const std::string & carried_tag,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle) -> SurfaceOutcome
{
    using manip_task_execution::SurfaceExtraObstacle;
    using manip_task_execution::SurfacePlan;
    using manip_task_execution::SurfacePlaceRules;
    using manip_task_execution::SurfacePlannerOptions;

    if (!surface_grid_subscription_ || surface_grid_subscription_->get_publisher_count() == 0) {
        RCLCPP_WARN(
            get_logger(),
            "[SUPERFICIE] workstation_surface_node nao esta no ar (sem publisher em %s) — "
            "poses fixas.",
            surface_grid_topic_.c_str());
        return SurfaceOutcome::kNotAvailable;
    }
    double tabletop = 0.0;
    if (!tabletopZForPose(arm, table_pose, &tabletop)) {
        RCLCPP_WARN(get_logger(), "[SUPERFICIE] sem juntas da pose '%s' — sem cota do tampo.", table_pose.c_str());
        return SurfaceOutcome::kNotAvailable;
    }
    // O detector de superficie recebe a cota do TAMPO usada no alvo (medida ou pose).
    const double target_z = surfaceTargetZ(tabletop, table_pose, &tabletop);
    publishTablePlaneZ(tabletop);

    // Ponto preferido = FK da pose ensinada da mesa (confortavel p/ o braco).
    Eigen::Vector3d p_named(0.0, 0.30, target_z);
    {
        std::array<double, 5> q_named{};
        if (manip_task_execution::ArmMotion::namedPoseJoints(arm, table_pose, q_named)) {
            Eigen::Matrix3d rot;
            manip_task_execution::forwardKinematics(
                q_named, manip_task_execution::ArmModel{}, p_named, rot);
        }
    }

    SurfacePlaceRules rules;
    rules.cube_size_m = surface_cube_size_m_;
    rules.footprint_radius_m = surface_footprint_radius_m_;
    rules.edge_clearance_m = surface_edge_clearance_m_;
    rules.object_clearance_m = surface_object_clearance_m_;
    rules.wall_clearance_m = surface_wall_clearance_m_;
    rules.zone_depth_m = surface_zone_depth_m_;
    rules.safety_margin_m = surface_safety_margin_m_;
    {
        const std::string spec = goal_handle->get_goal()->wall_sides.empty() ?
            surface_wall_sides_default_ : goal_handle->get_goal()->wall_sides;
        std::vector<std::string> unknown;
        manip_task_execution::parseWallSides(spec, &rules.wall_left, &rules.wall_right, &unknown);
        for (const auto & u : unknown) {
            RCLCPP_WARN(get_logger(), "[SUPERFICIE] wall_sides: token '%s' desconhecido — ignorado.", u.c_str());
        }
    }
    SurfacePlannerOptions opts;
    opts.preferred_x = p_named.x();
    opts.preferred_y = p_named.y();
    opts.weight_obstacle_clearance = surface_weight_obstacle_;
    opts.weight_edge_clearance = surface_weight_edge_;
    opts.weight_preferred_distance = surface_weight_preferred_;
    // A folga desejada so' rende nota se o teto deixar (teto >= desejada).
    opts.clearance_cap_m = std::max(surface_clearance_cap_m_, surface_desired_object_clearance_m_);
    opts.desired_object_clearance_m = surface_desired_object_clearance_m_;
    opts.weight_below_desired_clearance = surface_weight_below_desired_;
    opts.max_candidates = std::max(1, surface_max_ik_candidates_ * 3);
    opts.candidate_spacing_m = surface_candidate_spacing_m_;
    opts.max_reach_radius_m = surface_max_reach_radius_m_;
    opts.island_max_cells = surface_island_max_cells_;
    if (!manip_task_execution::parseFrontPriorMode(surface_front_prior_mode_, &opts.front_prior_mode)) {
        RCLCPP_WARN(
            get_logger(), "[SUPERFICIE] surface_front_prior_mode='%s' desconhecido — usando camera_first.",
            surface_front_prior_mode_.c_str());
        opts.front_prior_mode = manip_task_execution::FrontPriorMode::kCameraFirst;
    }
    if (surface_front_fallback_enabled_) {
        opts.fallback_front_y = surface_front_fallback_y_m_;
        opts.front_prior_y = surface_front_fallback_y_m_;
        opts.front_prior_tolerance_m = std::max(surface_front_prior_tolerance_m_, surface_front_lidar_max_dev_m_);
    }
    // Frente medida pelo LiDAR (face da mesa): vira fallback E prior
    // apertado para validar a frente vista pela camera.
    std::vector<std::pair<double, double>> lidar_pts;
    if (surface_front_lidar_enabled_) {
        lidar_pts = lidarPointsInArmFrame();
    }
    if (surface_front_lidar_enabled_ && !lidar_pts.empty()) {
        const auto y_lidar = frontFromLidar(lidar_pts, surface_front_fallback_y_m_);
        if (y_lidar) {
            opts.fallback_front_y = *y_lidar;
            opts.front_prior_y = *y_lidar;
            opts.front_prior_tolerance_m = surface_front_prior_tolerance_m_;
        }
    }
    RCLCPP_INFO(
        get_logger(),
        "[SUPERFICIE] tampo z=%.3f, alvo z=%.3f, preferido [%.3f %.3f], paredes L=%d R=%d, "
        "frente fallback %s (prior +-%.2f, modo %s)",
        tabletop, target_z, p_named.x(), p_named.y(), rules.wall_left ? 1 : 0,
        rules.wall_right ? 1 : 0,
        opts.fallback_front_y ? std::to_string(*opts.fallback_front_y).substr(0, 5).c_str() : "-",
        opts.front_prior_tolerance_m, manip_task_execution::frontPriorModeName(opts.front_prior_mode));

    publishStage(goal_handle, "surface_observing");
    tags_->waitForCameraStream("PLACE superficie");
    publishSurfaceObserve(true);

    std::vector<std::string> poses = surface_observe_poses_;
    if (poses.empty()) {
        poses.push_back("pegar_obj");
    }
    std::optional<SurfacePlan> plan;
    // Obstaculos extras da ULTIMA vista: reaproveitados no replanejamento
    // so' por cor.
    std::vector<SurfaceExtraObstacle> extra;
    for (std::size_t k = 0; k < poses.size(); ++k) {
        const std::string & pose = poses[k];
        if (!(k == 0 && pose == "pegar_obj")) {
            publishStage(goal_handle, "surface_observe_move");
            RCLCPP_INFO(get_logger(), "[SUPERFICIE] indo observar de %s.", pose.c_str());
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget(pose);
            if (pose != "pegar_obj") {
                surface_arm_moved_ = true;
            } 
            if (!motion_->planAndExecute(arm, "surface observe " + pose)) {
                publishSurfaceObserve(false);
                return SurfaceOutcome::kMoveFailed;
            }
            if (pose == "pegar_obj") {
                surface_arm_moved_ = false;
            }
        }
        const rclcpp::Time stopped = this->get_clock()->now();
        std::uint64_t count0 = 0;
        (void)latestSurfaceGrid(&count0);
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, surface_observe_settle_ms_)))) {
            publishSurfaceObserve(false);
            return SurfaceOutcome::kMoveFailed;
        }
        // Tags/containers por TF (dwell slot_observe_dwell_sec, durante o
        // qual as grades chegam) + memoria.
        std::map<std::string, TableObstacle> obstacles;
        if (!observeTableObstacles(
                carried_tag, Eigen::Vector3d(p_named.x(), p_named.y(), target_z), stopped, obstacles))
        {
            publishSurfaceObserve(false);
            return SurfaceOutcome::kMoveFailed;  // cancelado
        }
        addMemoryObstacles(ws, carried_tag, obstacles);
        if (!waitForSurfaceFrames(stopped, count0, surface_min_frames_, surface_observe_timeout_sec_)) {
            RCLCPP_WARN(
                get_logger(),
                "[SUPERFICIE] %s: sem %d grade(s) nova(s) em %.1f s — usando o que houver.",
                pose.c_str(), surface_min_frames_, surface_observe_timeout_sec_);
        }
        if (cancellationRequested()) {
            publishSurfaceObserve(false);
            return SurfaceOutcome::kMoveFailed;
        }
        extra.clear();
        for (const auto & kv : obstacles) {
            SurfaceExtraObstacle ob;
            ob.x = kv.second.p.x();
            ob.y = kv.second.p.y();
            ob.radius_m = surfaceObstacleRadius(kv.second);
            ob.label = kv.first;
            extra.push_back(ob);
            RCLCPP_INFO(
                get_logger(), "[SUPERFICIE] obstaculo extra %-24s x=%+.3f y=%.3f r=%.3f (%s)",
                ob.label.c_str(), ob.x, ob.y, ob.radius_m, kv.second.origin.c_str());
        }
        const auto grid_msg = latestSurfaceGrid();
        if (!grid_msg) {
            RCLCPP_WARN(get_logger(), "[SUPERFICIE] %s: nenhuma grade recebida.", pose.c_str());
            continue;
        }
        const manip_task_execution::SurfaceGrid grid = toSurfaceGrid(*grid_msg);
        SurfacePlan p = manip_task_execution::planSurfacePlacement(grid, rules, extra, opts);
        RCLCPP_INFO(
            get_logger(), "[SUPERFICIE] vista %zu/%zu (%s): %s",
            k + 1, poses.size(), pose.c_str(), p.diagnostics.c_str());
        plan = p;
        const bool walls_ok =
            (!rules.wall_left || rules.wall_left_x || p.left.found) &&
            (!rules.wall_right || rules.wall_right_x || p.right.found);
        // Completo = da para soltar com seguranca desta vista: tampo visto,
        // candidato livre (o cubo inteiro em celulas CONHECIDAS — o que
        // esta fora da vista nao atrapalha) e, se ha parede declarada, a
        // borda daquele lado vista (ou o x da parede pelo LiDAR). A
        // frente pode vir do docking (fallback): com o cubo na garra ela
        // raramente aparece inteira na imagem.
        const bool complete =
            p.table_seen && p.front.found && !p.candidates.empty() && walls_ok;
        if (surface_observe_lazy_ && complete) {
            break;
        }
        if (!surface_observe_lazy_ && k + 1 < poses.size()) {
            continue;
        }
    }
    publishSurfaceObserve(false);

    if (!plan || !plan->table_seen) {
        RCLCPP_WARN(get_logger(), "[SUPERFICIE] mesa nao vista pela camera.");
        last_surface_summary_ = "mesa_nao_vista";
        return SurfaceOutcome::kTableNotSeen;
    }
    // Replanejamento SO' POR COR (2026-10-21): as vistas deram 0 candidatos
    // e a grade levou profundidade (difere da grade so' por cor): na run
    // da WS1 a profundidade a 0,31 m pintou 2 mil falsos obstaculos e 1,7
    // mil falsos "fora". Uma vez, antes das poses fixas.
    std::string color_note;
    if (plan->candidates.empty() && surface_replan_color_enabled_) {
        const auto depth_msg = latestSurfaceGrid();
        const auto color_msg = latestSurfaceGridColor();
        if (!color_msg) {
            RCLCPP_WARN(
                get_logger(), "[SUPERFICIE] sem grade so' por cor em %s — sem replanejamento.",
                surface_grid_color_topic_.c_str());
        } else if (depth_msg && color_msg->data == depth_msg->data) {
            RCLCPP_INFO(get_logger(), "[SUPERFICIE] grade sem profundidade (igual a so' por cor) — sem replanejamento.");
        } else if (depth_msg &&
            std::abs((rclcpp::Time(color_msg->header.stamp) - rclcpp::Time(depth_msg->header.stamp)).seconds()) > 2.0)
        {
            RCLCPP_WARN(
                get_logger(), "[SUPERFICIE] grade so' por cor desencontrada da grade (%.1f s) — sem replanejamento.",
                (rclcpp::Time(color_msg->header.stamp) - rclcpp::Time(depth_msg->header.stamp)).seconds());
        } else {
            publishStage(goal_handle, "surface_replanning_color");
            RCLCPP_WARN(
                get_logger(),
                "[SUPERFICIE] 0 candidatos com a grade com profundidade (%s) — replanejando so' pela cor.",
                plan->rejectionSummary().c_str());
            const manip_task_execution::SurfaceGrid grid_color = toSurfaceGrid(*color_msg);
            SurfacePlan pc = manip_task_execution::planSurfacePlacement(grid_color, rules, extra, opts);
            RCLCPP_INFO(get_logger(), "[SUPERFICIE] vista so' por cor: %s", pc.diagnostics.c_str());
            color_note = " [cor: " + pc.rejectionSummary() + "]";
            if (pc.table_seen && !pc.candidates.empty()) {
                plan = pc;
                last_surface_summary_ = "replanejada_cor: " + pc.rejectionSummary();
            }
        }
    }
    if (plan->candidates.empty()) {
        RCLCPP_WARN(
            get_logger(), "[SUPERFICIE] nenhum ponto livre que respeite as regras: %s%s (%s).",
            plan->rejectionSummary().c_str(), color_note.c_str(), plan->diagnostics.c_str());
        last_surface_summary_ = "sem_espaco: " + plan->rejectionSummary() + color_note;
        return SurfaceOutcome::kNoSpace;
    }
    if (plan->front.from_fallback) {
        RCLCPP_WARN(
            get_logger(),
            "[SUPERFICIE] frente da mesa %s pela camera — profundidade da zona pela frente "
            "de referencia (y=%.3f, %s).",
            plan->front.rejected_by_prior ? "REJEITADA (longe do prior)" :
            (plan->front.rejected_by_slope ? "REJEITADA (inclinada demais)" : "NAO vista"),
            plan->front.y0, opts.front_prior_y ? "LiDAR/docking" : "docking");
    } else if (opts.front_prior_y && plan->front.prior_deviation_m > opts.front_prior_tolerance_m) {
        RCLCPP_WARN(
            get_logger(),
            "[SUPERFICIE] frente vista pela camera (y=%.3f, %d pts) a %.1f cm do prior %.3f — "
            "vale a camera (%s); docking torto?",
            plan->front.y0, plan->front.support, plan->front.prior_deviation_m * 100.0,
            *opts.front_prior_y, manip_task_execution::frontPriorModeName(opts.front_prior_mode));
    }

    // ---- IK nos melhores candidatos ----
    publishStage(goal_handle, "surface_selecting");
    const std::vector<double> tilts = manip_task_execution::tiltLadderRad(surface_tilt_ladder_deg_);
    std::vector<SurfaceChoice> feasible;
    int tried = 0;
    for (const auto & cand : plan->candidates) {
        if (tried >= std::max(1, surface_max_ik_candidates_)) {break;}
        ++tried;
        SurfaceChoice ch;
        ch.cand = cand;
        ch.target = Eigen::Vector3d(cand.x, cand.y, target_z);
        const Eigen::Vector3d lift = ch.target + Eigen::Vector3d(0.0, 0.0, surface_pre_lift_m_);
        bool ok = false;
        for (const double tilt : tilts) {
            if (manip_task_execution::solveIk(ch.target, tilt, 0.0, ch.q) &&
                manip_task_execution::solveIk(lift, tilt, 0.0, ch.q_lift))
            {
                ch.tilt = tilt;
                ok = true;
                break;
            }
        }
        if (!ok) {
            RCLCPP_INFO(get_logger(), "[SUPERFICIE] candidato [%.3f %.3f] nota %.3f: sem IK.", cand.x, cand.y, cand.score);
            continue;
        }
        // Linha dos dedos: menor giro do punho (qualquer yaw serve p/ cubo).
        ch.q[4] = manip_task_execution::computeWristForCubeYaw(0.0, ch.q[0], ch.tilt);
        ch.q_lift[4] = ch.q[4];
        feasible.push_back(ch);
        RCLCPP_INFO(
            get_logger(),
            "[SUPERFICIE] candidato [%.3f %.3f] nota %.3f folga obj %.1f cm borda %.1f cm prof %.1f cm: "
            "IK ok a %.0f graus -> j [%.3f %.3f %.3f %.3f %.3f]",
            cand.x, cand.y, cand.score, cand.clearance_obstacle_m * 100.0,
            cand.clearance_edge_m * 100.0, cand.depth_from_front_m * 100.0,
            ch.tilt * 180.0 / M_PI, ch.q[0], ch.q[1], ch.q[2], ch.q[3], ch.q[4]);
        if (feasible.size() >= 3) {break;}
    }
    if (feasible.empty()) {
        last_unreachable_targets_.clear();
        for (const auto & cand : plan->candidates) {
            last_unreachable_targets_.emplace_back(cand.x, cand.y, target_z);
            if (last_unreachable_targets_.size() >= 8) {break;}
        }
        RCLCPP_ERROR(
            get_logger(),
            "[SUPERFICIE] %d candidato(s) livres, nenhum com IK (melhor [%.3f %.3f %.3f]) — fora de alcance.",
            tried, plan->candidates.front().x, plan->candidates.front().y, target_z);
        last_surface_summary_ = "alvo_fora_de_alcance: " + std::to_string(tried) + " candidato(s) sem IK; " +
            plan->rejectionSummary();
        return SurfaceOutcome::kUnreachable;
    }

    // ---- Aproximacao: sempre a partir de pegar_obj ----
    if (surface_arm_moved_) {
        publishStage(goal_handle, "surface_return_pegar_obj");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (!motion_->planAndExecute(arm, "surface return pegar_obj before approach")) {
            return SurfaceOutcome::kMoveFailed;
        }
        surface_arm_moved_ = false;
    }
    for (std::size_t a = 0; a < feasible.size() && a < 2; ++a) {
        const SurfaceChoice & ch = feasible[a];
        const std::size_t n_obs = static_cast<std::size_t>(plan->n_obstacle > 0 ? 1 : 0);
        (void)n_obs;
        publishStage(goal_handle, "surface_approach");
        RCLCPP_INFO(
            get_logger(),
            "[SUPERFICIE] alvo [%.3f %.3f %.3f] (ferramenta a %.0f graus, folga obj %.1f cm, borda %.1f cm, "
            "%.1f cm da frente) — elevacao %.0f mm acima e descida vertical.",
            ch.target.x(), ch.target.y(), ch.target.z(), ch.tilt * 180.0 / M_PI,
            ch.cand.clearance_obstacle_m * 100.0, ch.cand.clearance_edge_m * 100.0,
            ch.cand.depth_from_front_m * 100.0, surface_pre_lift_m_ * 1000.0);
        if (!motion_->moveJointsLast(arm, ch.q_lift, {1, 2}, "surface above target")) {
            return SurfaceOutcome::kMoveFailed;
        }
        if (!motion_->moveToJoints(arm, ch.q, "surface descend")) {
            return SurfaceOutcome::kMoveFailed;
        }
        Eigen::Vector3d actual = ch.target;
        const double err = tcpErrorByFk(arm, ch.target, &actual);
        const double err_xy = err < 0.0 ? -1.0 :
            std::hypot(actual.x() - ch.target.x(), actual.y() - ch.target.y());
        const double err_z = err < 0.0 ? 0.0 : std::abs(actual.z() - ch.target.z());
        if (err < 0.0) {
            RCLCPP_WARN(get_logger(), "[SUPERFICIE] sem joint_states para conferir a chegada — soltando sem conferir.");
        } else if (err_xy > surface_arrival_xy_tolerance_m_ || err_z > surface_arrival_z_tolerance_m_) {
            RCLCPP_WARN(
                get_logger(),
                "[SUPERFICIE] chegada fora da tolerancia (xy %.1f cm > %.1f ou z %.1f cm > %.1f) — subindo.",
                err_xy * 100.0, surface_arrival_xy_tolerance_m_ * 100.0,
                err_z * 100.0, surface_arrival_z_tolerance_m_ * 100.0);
            (void)motion_->moveToJoints(arm, ch.q_lift, "surface back up (arrival)");
            publishStage(goal_handle, "surface_recover_pegar_obj");
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("pegar_obj");
            if (!motion_->planAndExecute(arm, "surface recover pegar_obj")) {
                return SurfaceOutcome::kMoveFailed;
            }
            if (a + 1 < feasible.size() && a + 1 < 2) {
                RCLCPP_WARN(get_logger(), "[SUPERFICIE] tentando o proximo candidato.");
                continue;
            }
            return SurfaceOutcome::kArrivalFailed;
        } else {
            RCLCPP_INFO(
                get_logger(),
                "[SUPERFICIE] em posicao (erro FK %.1f cm: dx %+.1f dy %+.1f dz %+.1f cm) — soltando.",
                err * 100.0, (actual.x() - ch.target.x()) * 100.0,
                (actual.y() - ch.target.y()) * 100.0, (actual.z() - ch.target.z()) * 100.0);
        }
        last_slot_decision_ = SlotDecision{
            "superficie", table_pose, ch.target, ch.cand.clearance_obstacle_m, std::nullopt};
        stack_lift_q_ = ch.q_lift;   // subida vertical apos soltar (runPlaceCycle)
        return SurfaceOutcome::kOk;
    }
    return SurfaceOutcome::kArrivalFailed;
}
