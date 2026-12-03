// MESA DE PRECISAO (PP): mede o furo e o cubo pela camera (pp_furo_node),
// solta no slot e, se o cubo ficou fora do furo, empurra com os dedos.
#include "place_action_server.hpp"

bool PlaceActionServer::isPpSlot(const std::string & frame) const
{
    const std::optional<int> id = manip_task_execution::tagIdFromFrame(frame);
    return id && std::find(
        pp_slot_tag_ids_.begin(), pp_slot_tag_ids_.end(),
        static_cast<int64_t>(*id)) != pp_slot_tag_ids_.end();
}

/// Pede uma medida ao pp_furo_node. Chamar com o braco PARADO.
auto PlaceActionServer::ppMedir(const std::string & slot_frame) -> PpMedida
{
    PpMedida m;
    std_msgs::msg::String slot;
    slot.data = slot_frame;
    pp_slot_pub_->publish(slot);
    if (!pp_medir_client_->wait_for_service(std::chrono::seconds(1))) {
        m.texto = "pp_furo_node fora do ar";
        return m;
    }
    auto fut = pp_medir_client_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto inicio = std::chrono::steady_clock::now();
    while (fut.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (cancellationRequested() || !rclcpp::ok() ||
            std::chrono::steady_clock::now() - inicio > std::chrono::seconds(8))
        {
            m.texto = "sem resposta do pp_furo_node";
            return m;
        }
    }
    const auto res = fut.get();
    m.texto = res->message;
    if (!res->success) {
        return m;
    }
    m.furo_visto = res->message.find("furo=visto") != std::string::npos;
    m.lat = manip_task_execution::parseKeyValue(res->message, "lat_mm", 0.0) / 1000.0;
    m.rad = manip_task_execution::parseKeyValue(res->message, "rad_mm", 0.0) / 1000.0;
    m.giro = manip_task_execution::parseKeyValue(res->message, "giro_graus", 0.0) * M_PI / 180.0;
    m.alt = manip_task_execution::parseKeyValue(res->message, "alt_mm", 0.0) / 1000.0;
    // Medida absurda (tag trocada, reflexo): vale como "nao mediu".
    m.ok = std::abs(m.lat) < 0.12 && std::abs(m.rad) < 0.12 && std::abs(m.giro) < 0.5 &&
        m.alt > 0.0 && m.alt < 0.15;
    return m;
}

auto PlaceActionServer::placeOnPpSlot(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::string & slot_frame,
    const std::string & table_pose,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle) -> StackOutcome
{
    if (pp_slot_ocupado_ == slot_frame) {
        return StackOutcome::kBaseNotSeen;   // ja' avisado no log; o bloco volta ao pote
    }
    // 1) Tag do slot: a leitura de garra vazia (preObserveStackBase) ou, sem ela, agora.
    geometry_msgs::msg::TransformStamped tf;
    if (stack_preseen_base_ && stack_preseen_base_->frame == slot_frame) {
        tf = stack_preseen_base_->tf;
    } else {
        publishStage(goal_handle, "pp_procurando_slot");
        tags_->waitForCameraStream("PLACE");
        if (!stackReadBase(slot_frame, tf, std::nullopt, "pp detect " + slot_frame)) {
            return StackOutcome::kBaseNotSeen;
        }
    }
    const Eigen::Vector3d tag_p = manip_task_execution::TagPerception::position(tf);
    if (tag_p.y() < 0.10) {
        RCLCPP_WARN(
            get_logger(), "[PP] %s em y=%.3f (atras/sob o braco) - nao solto.",
            slot_frame.c_str(), tag_p.y());
        return StackOutcome::kBaseNotSeen;
    }
    const double tag_yaw = manip_task_execution::TagPerception::yaw(tf);
    const Eigen::Vector3d fora = manip_task_execution::ppAxisAwayFromRobot(tag_p, tag_yaw);
    // TCP = face de cima do cubo. Soltura nominal: fundo do cubo
    // ref_drop_clearance acima do tampo (a tag do slot esta' no tampo).
    const double z_solto = tag_p.z() + cube_height_m_ + ref_drop_clearance_m_;
    // Onde o TCP comandado tem de estar para o cubo ficar em cima do furo.
    // Comeca num palpite e e' RECALCULADO a cada parada pela camera.
    Eigen::Vector2d alvo(
        tag_p.x() - pp_tag_ate_o_furo_m_ * fora.x(), tag_p.y() - pp_tag_ate_o_furo_m_ * fora.y());
    // Camera virada para a frente: dedos a -90 graus do eixo "para fora" da
    // tag. Com o adesivo colado como os de hoje isso e' yaw(dedos) = yaw(tag)
    // (conferido no robo em 16/11); pelo eixo, vale mesmo se um adesivo
    // estiver girado de 90 ou 180 graus.
    double yaw_garra = manip_task_execution::ppCameraForwardYaw(fora);
    std::array<double, 5> q{};
    Eigen::Vector3d tcp_cmd(alvo.x(), alvo.y(), z_solto);
    RCLCPP_INFO(
        get_logger(),
        "[PP] %s: tag em [%.3f %.3f %.3f], palpite do furo [%.3f %.3f] (%.0f mm antes da tag); "
        "chegando em %zu parada(s).",
        slot_frame.c_str(), tag_p.x(), tag_p.y(), tag_p.z(), alvo.x(), alvo.y(),
        pp_tag_ate_o_furo_m_ * 1000.0, std::min(pp_recuo_m_.size(), pp_altura_m_.size()));

    // 0 = chegou; 1 = sem IK; 2 = movimento falhou / cancelado.
    const auto ir = [&](double recuo, double altura, const std::string & etapa) -> int {
            const Eigen::Vector3d tcp(
                alvo.x() - recuo * fora.x(), alvo.y() - recuo * fora.y(), z_solto + altura);
            std::array<double, 5> qn{};
            if (!manip_task_execution::solveIk(tcp, 0.0, 0.0, qn)) {
                return 1;
            }
            qn[4] = std::remainder(qn[0] + M_PI - yaw_garra, 2.0 * M_PI);
            publishStage(goal_handle, etapa);
            stack_arm_moved_ = true;
            if (!motion_->moveToJoints(arm, qn, etapa + " " + slot_frame)) {
                return 2;
            }
            q = qn;
            tcp_cmd = tcp;
            return sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_))) ?
                   0 : 2;
        };
    const auto recalcular = [&](const PpMedida & m) {
            const Eigen::Vector2d p(tcp_cmd.x(), tcp_cmd.y());
            const Eigen::Vector2d r = p.normalized();
            const Eigen::Vector2d l(-r.y(), r.x());
            alvo = p + m.rad * r + m.lat * l;
            yaw_garra += std::max(-0.26, std::min(0.26, m.giro));
        };

    const std::size_t n = std::min(pp_recuo_m_.size(), pp_altura_m_.size());
    if (n == 0) {
        RCLCPP_ERROR(get_logger(), "[PP] pp_recuo_m/pp_altura_m vazios.");
        return StackOutcome::kNoIk;
    }
    PpMedida med;
    bool mediu = false;
    std::optional<std::array<double, 5>> q_olhar;   // 1a parada alcancada (ajuste depois de soltar)
    for (std::size_t i = 0; i < n; ++i) {
        const bool ultima = i + 1 == n;
        const int rc = ir(
            pp_recuo_m_[i], pp_altura_m_[i],
            ultima ? "pp_sobre_o_furo" : "pp_aproximando_" + std::to_string(i + 1));
        if (rc == 2) {
            return StackOutcome::kMoveFailed;
        }
        if (rc == 1) {
            if (!ultima) {
                RCLCPP_WARN(get_logger(), "[PP] parada %zu sem IK - pulo para a seguinte.", i + 1);
                continue;
            }
            RCLCPP_ERROR(
                get_logger(), "[PP] sem IK a 0 grau em cima do furo [%.3f %.3f %.3f] - fora de alcance.",
                alvo.x(), alvo.y(), z_solto + pp_altura_m_[i]);
            last_unreachable_targets_ = {Eigen::Vector3d(alvo.x(), alvo.y(), z_solto)};
            return StackOutcome::kUnreachable;
        }
        if (!q_olhar) {
            q_olhar = q;
        }
        med = ppMedir(slot_frame);
        RCLCPP_INFO(
            get_logger(), "[PP] parada %zu/%zu (%.0f mm antes, %.0f mm acima): %s", i + 1, n,
            pp_recuo_m_[i] * 1000.0, pp_altura_m_[i] * 1000.0, med.texto.c_str());
        if (med.ok) {
            // Em cima do furo o cubo deve estar a ~0 dele; nas paradas de
            // antes, ainda a `recuo` do furo. O alvo novo vale para as duas.
            recalcular(med);
            mediu = true;
        }
    }
    // 2) Em cima do furo: corrige ate' a tolerancia (poucas vezes).
    for (int c = 0; med.ok && c < pp_correcoes_max_; ++c) {
        const double falta = std::hypot(tcp_cmd.x() - alvo.x(), tcp_cmd.y() - alvo.y());
        if (falta <= pp_tolerancia_m_ && std::abs(med.giro) < 0.017) {
            break;
        }
        RCLCPP_INFO(
            get_logger(), "[PP] corrigindo em cima do furo: faltam %.1f mm, giro %+.1f graus.",
            falta * 1000.0, med.giro * 180.0 / M_PI);
        const int rc = ir(0.0, pp_altura_m_[n - 1], "pp_corrigindo");
        if (rc == 2) {
            return StackOutcome::kMoveFailed;
        }
        if (rc == 1) {
            break;
        }
        med = ppMedir(slot_frame);
        RCLCPP_INFO(get_logger(), "[PP] depois da correcao %d: %s", c + 1, med.texto.c_str());
        if (med.ok) {
            recalcular(med);
        }
    }
    if (!mediu) {
        RCLCPP_WARN(
            get_logger(),
            "[PP] a camera nao mediu o furo em nenhuma parada (%s) - deso reto pelo palpite da tag.",
            med.texto.c_str());
    }
    // 3) Desce reto em z. Com medida, da altura VISTA do fundo do cubo (o
    // braco cede de 7 a 13 mm com o cubo) ate' pp_entra_no_furo_m abaixo do
    // tampo; sem medida, a altura nominal da ultima parada, como antes.
    const double desce = std::max(
        0.008, std::min(0.035, med.ok ? med.alt + pp_entra_no_furo_m_ : pp_altura_m_[n - 1]));
    const Eigen::Vector3d tcp_final(alvo.x(), alvo.y(), tcp_cmd.z() - desce);
    std::array<double, 5> q_final{};
    if (!manip_task_execution::solveIk(tcp_final, 0.0, 0.0, q_final)) {
        RCLCPP_ERROR(
            get_logger(), "[PP] sem IK para a descida ate' [%.3f %.3f %.3f].",
            tcp_final.x(), tcp_final.y(), tcp_final.z());
        return StackOutcome::kNoIk;
    }
    q_final[4] = std::remainder(q_final[0] + M_PI - yaw_garra, 2.0 * M_PI);
    stack_lift_q_ = q;   // subida apos soltar: volta para a ultima parada
    RCLCPP_INFO(
        get_logger(), "[PP] descendo reto %.0f mm (fundo do cubo %s a %.0f mm do tampo) e soltando.",
        desce * 1000.0, med.ok ? "visto" : "estimado",
        (med.ok ? med.alt : pp_altura_m_[n - 1]) * 1000.0);
    publishStage(goal_handle, "pp_descendo");
    if (!motion_->moveToJoints(arm, q_final, "pp descend " + slot_frame)) {
        return StackOutcome::kMoveFailed;
    }
    last_slot_decision_ = SlotDecision{"pp:" + slot_frame, table_pose, tcp_final, 0.0, std::nullopt};
    if (q_olhar) {
        pp_ajuste_ = PpAjuste{slot_frame, *q_olhar, tcp_final.z(), tag_p, fora};
    }
    return StackOutcome::kOk;
}

/// Dedos (manip_joint6 = esquerdo, manip_joint7 = direito) para estas posicoes.
bool PlaceActionServer::ppMoverDedos(
    const std::shared_ptr<MoveGroupInterface> & gripper, double j6, double j7,
    const std::string & label)
{
    gripper->setStartStateToCurrentState();
    gripper->setJointValueTarget(
        std::map<std::string, double>{{"manip_joint6", j6}, {"manip_joint7", j7}});
    return motion_->planAndExecute(gripper, label);
}

// AJUSTE DO CUBO DEPOIS DE SOLTAR NA PP (2026-11-26, pedido do operador):
// empurra com os dedos o cubo que ficou fora do furo.
//   1) volta a' 1a parada do place e le a tag do CUBO e a do SLOT na mesma
//      imagem (erro relativo, sem depender da calibracao camera-braco);
//   2) furo = tag do slot + pp_ajuste_tag_ate_o_furo_m; erro em 2 eixos
//      (direcao tag<->furo e de lado, ao longo da fileira);
//   3) dentro de pp_ajuste_tolerancia_m: nada a fazer;
//   4) fora: desce sobre o furo com a linha dos dedos no eixo de maior erro;
//      o dedo do lado para onde o cubo escapou fecha mais (empurra), o outro
//      menos (nao prende); qual dedo e' qual sai do TF dos dedos;
//   5) olha de novo e empurra o OUTRO eixo se ainda estiver fora (cada eixo
//      no maximo 1 vez).
void PlaceActionServer::ppAjustarCubo(
    const std::shared_ptr<MoveGroupInterface> & arm,
    const std::shared_ptr<MoveGroupInterface> & gripper,
    const std::string & cube_frame,
    const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
{
    if (!this->get_parameter("pp_ajuste_habilitado").as_bool() || !pp_ajuste_ ||
        cube_frame.empty())
    {
        return;
    }
    const PpAjuste ctx = *pp_ajuste_;
    const double tag_ate_furo = this->get_parameter("pp_ajuste_tag_ate_o_furo_m").as_double();
    const double tol = this->get_parameter("pp_ajuste_tolerancia_m").as_double();
    const int max_empurroes = static_cast<int>(this->get_parameter("pp_ajuste_max").as_int());
    const double dedo_aberto = this->get_parameter("pp_ajuste_dedo_aberto").as_double();
    const double dedo_aberto_lado = this->get_parameter("pp_ajuste_dedo_aberto_lado").as_double();
    const double dedo_empurra = this->get_parameter("pp_ajuste_dedo_empurra").as_double();
    const double dedo_apoio = this->get_parameter("pp_ajuste_dedo_apoio").as_double();
    const double z_extra = this->get_parameter("pp_ajuste_z_extra_m").as_double();
    const double pre_lift = std::max(0.0, this->get_parameter("pp_ajuste_pre_lift_m").as_double());

    // 2026-11-26 (operador: "quando ele faz verificacao final, ele tem que ver se
    // esta torto, e se tiver precisa ajustar. Principalmente no outro eixo da
    // tag"): cada eixo e' empurrado no maximo UMA vez (antes repetia o mesmo
    // eixo: "fazendo o ajuste mais de uma vez"). Depois do 1o empurrao ele
    // olha de novo (verificacao final) e, se o OUTRO eixo estiver fora,
    // empurra nele; depois do ultimo empurrao nao olha mais.
    bool fez_tag = false, fez_lado = false;
    for (int empurroes = 0; ; ++empurroes) {
        // 1) Olhar.
        publishStage(goal_handle, "pp_ajuste_olhando");
        if (!motion_->moveToJoints(arm, ctx.q_olhar, "pp ajuste olhar " + ctx.slot_frame)) {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] nao voltei a' pose de olhar - sem ajuste.");
            return;
        }
        const rclcpp::Time parou = this->get_clock()->now();
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_)))) {
            return;
        }
        geometry_msgs::msg::TransformStamped tf_slot, tf_cubo;
        const bool viu_slot =
            stackReadBase(ctx.slot_frame, tf_slot, parou, "pp ajuste " + ctx.slot_frame, verifyTimeout());
        const bool viu_cubo =
            stackReadBase(cube_frame, tf_cubo, parou, "pp ajuste " + cube_frame, verifyTimeout());
        if (cancellationRequested()) {
            return;
        }
        // 2026-11-26 (operador): "caso ele nao veja a tag de referencia quer dizer
        // que a tag esta em cima da de referencia, entao precisa fazer o ajuste".
        // Sem a tag do slot: vale a posicao dela lida ANTES de soltar (a base
        // nao andou) e o ajuste e' feito mesmo dentro da tolerancia. Sem a tag
        // do slot E sem a do cubo (cubo tombado sobre ela): o cubo esta' sobre
        // a tag do slot.
        const Eigen::Vector3d t = viu_slot ? manip_task_execution::TagPerception::position(tf_slot) : ctx.tag_p;
        const Eigen::Vector3d fora = viu_slot ? manip_task_execution::ppAxisAwayFromRobot(t, manip_task_execution::TagPerception::yaw(tf_slot)) : ctx.fora;   // robo -> tag
        const Eigen::Vector3d lado(-fora.y(), fora.x(), 0.0);
        const Eigen::Vector3d furo = t - tag_ate_furo * fora;
        if (!viu_cubo && viu_slot) {
            RCLCPP_WARN(
                get_logger(), "[PP-AJUSTE] vi %s mas nao a tag do cubo %s - sem ajuste.",
                ctx.slot_frame.c_str(), cube_frame.c_str());
            return;
        }
        // 2) Erro do cubo em relacao ao furo.
        const Eigen::Vector3d c = viu_cubo ? manip_task_execution::TagPerception::position(tf_cubo) : t;
        Eigen::Vector3d d = c - furo;
        d.z() = 0.0;
        double e_tag = d.dot(fora);   // + = mais perto da tag do slot
        const double e_lado = d.dot(lado);
        const bool forcar = !viu_slot;      // cubo cobrindo a tag do slot: ajusta sempre
        // 2026-11-28 (operador, de novo: "se a tag esta acima da tag de referencia,
        // e' pra puxar pra a borda da mesa, oposto do que esta"): tag do slot
        // tapada = cubo em cima dela, logo PUXA para a borda (erro +), qualquer que
        // seja a conta com a posicao velha da tag (lida antes de soltar, com o
        // cubo na garra e outra pose: deu -13.6 e -3.5 mm e empurrou para a tag).
        const double e_tag_medido = e_tag;
        if (forcar) {
            e_tag = std::max(std::abs(e_tag), tol);
        }
        if (!viu_slot) {
            RCLCPP_WARN(
                get_logger(),
                "[PP-AJUSTE] nao vi %s: o cubo esta' EM CIMA dela%s - ajusto pela posicao lida antes de soltar.",
                ctx.slot_frame.c_str(), viu_cubo ? "" : " (e a tag do cubo tambem nao aparece)");
        }
        RCLCPP_INFO(
            get_logger(),
            "[PP-AJUSTE] %s em [%.3f %.3f], furo estimado [%.3f %.3f] (%.0f mm antes de %s): "
            "erro %+.1f mm na direcao da tag (+ = mais perto dela), %+.1f mm de lado; tolerancia %.1f mm.",
            cube_frame.c_str(), c.x(), c.y(), furo.x(), furo.y(), tag_ate_furo * 1000.0,
            ctx.slot_frame.c_str(), e_tag_medido * 1000.0, e_lado * 1000.0, tol * 1000.0);
        if (forcar) {
            RCLCPP_WARN(
                get_logger(),
                "[PP-AJUSTE] %s tapada: o cubo esta' em cima dela - puxo para a borda da mesa.",
                ctx.slot_frame.c_str());
        }
        if (!forcar && std::abs(e_tag) <= tol && std::abs(e_lado) <= tol) {
            RCLCPP_INFO(
                get_logger(), "[PP-AJUSTE] cubo no furo%s.", empurroes > 0 ? " depois do ajuste" : "");
            return;
        }
        if (empurroes >= max_empurroes) {
            RCLCPP_WARN(
                get_logger(),
                "[PP-AJUSTE] cubo ainda fora (%+.1f mm na direcao da tag, %+.1f mm de lado) depois de "
                "%d empurrao(oes) - sigo.",
                e_tag * 1000.0, e_lado * 1000.0, empurroes);
            return;
        }
        // 2026-11-26 (operador: "faca o mesmo para a outra direcao, a unica coisa e'
        // que ele nao consegue estar em full open"): empurra no eixo de MAIOR erro;
        // a volta seguinte olha de novo e pega o outro eixo, se ainda precisar.
        //   tag<->furo: punho girado 90 graus, garra toda aberta (sem vizinhos nesse eixo);
        //   de lado (ao longo da fileira): punho do place, garra so' ate'
        //   pp_ajuste_dedo_aberto_lado (toda aberta bate nos blocos vizinhos).
        // Tag tapada pode puxar o eixo da tag de novo (ex.: o 1o empurrao levou o
        // cubo para cima da tag); o total segue limitado por pp_ajuste_max.
        const bool pode_tag = forcar || (!fez_tag && std::abs(e_tag) > tol);
        const bool pode_lado = !fez_lado && std::abs(e_lado) > tol;
        if (!pode_tag && !pode_lado) {
            RCLCPP_WARN(
                get_logger(),
                "[PP-AJUSTE] verificacao final: ainda fora (%+.1f mm na direcao da tag, %+.1f mm de lado), "
                "mas esse eixo ja' foi empurrado - sigo.",
                e_tag * 1000.0, e_lado * 1000.0);
            return;
        }
        const bool eixo_tag = pode_tag && (forcar || !pode_lado || std::abs(e_tag) >= std::abs(e_lado));
        (eixo_tag ? fez_tag : fez_lado) = true;
        if (empurroes > 0) {
            RCLCPP_INFO(
                get_logger(), "[PP-AJUSTE] verificacao final: %s fora (%+.1f mm) - ajusto.",
                eixo_tag ? "direcao da tag" : "de lado", (eixo_tag ? e_tag : e_lado) * 1000.0);
        }
        const Eigen::Vector3d eixo = eixo_tag ? fora : lado;
        const double e = eixo_tag ? e_tag : e_lado;
        const double aberto = eixo_tag ? dedo_aberto : dedo_aberto_lado;

        // 4) Punho com a linha dos dedos ao longo do eixo escolhido; dos dois
        //    giros possiveis, o de menor |j5|.
        const double yaw_dedos = std::atan2(eixo.y(), eixo.x());
        const auto pose_em = [&](double z, std::array<double, 5> & qo) {
                if (!manip_task_execution::solveIk(Eigen::Vector3d(furo.x(), furo.y(), z), 0.0, 0.0, qo)) {
                    return false;
                }
                const double a = std::remainder(qo[0] + M_PI - yaw_dedos, 2.0 * M_PI);
                const double b = std::remainder(a + M_PI, 2.0 * M_PI);
                qo[4] = std::abs(a) <= std::abs(b) ? a : b;
                return true;
            };
        const double z_empurra = ctx.z_soltura + z_extra;
        std::array<double, 5> q_pre{}, q_baixo{};
        if (!pose_em(z_empurra + pre_lift, q_pre) || !pose_em(z_empurra, q_baixo)) {
            RCLCPP_WARN(
                get_logger(), "[PP-AJUSTE] sem IK sobre o furo [%.3f %.3f %.3f] - sem ajuste.",
                furo.x(), furo.y(), z_empurra);
            return;
        }
        q_baixo[4] = q_pre[4];   // mesmo giro nas duas
        publishStage(goal_handle, "pp_ajuste_abrindo");
        if (!ppMoverDedos(gripper, aberto, aberto, "pp ajuste abrir")) {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] a garra nao abriu - sem ajuste.");
            return;
        }
        publishStage(goal_handle, "pp_ajuste_descendo");
        if (!motion_->moveToJoints(arm, q_pre, "pp ajuste pre " + ctx.slot_frame) ||
            !motion_->moveToJoints(arm, q_baixo, "pp ajuste desce " + ctx.slot_frame))
        {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] nao desci sobre o furo - sem ajuste.");
            (void)motion_->moveToJoints(arm, q_pre, "pp ajuste sobe (falha)");
            // Toda aberta os dedos esbarram nos vizinhos ao recolher.
            gripper->setStartStateToCurrentState();
            gripper->setNamedTarget("gripper_open");
            (void)motion_->planAndExecute(gripper, "pp ajuste reabrir normal");
            return;
        }
        // 5) Qual dedo esta' do lado +eixo: pelo TF dos dedos (frame do IK).
        bool esquerdo_lado_mais = false;
        try {
            const auto pl = tags_->tfBuffer()->lookupTransform(
                ik_reference_frame_, "finger_left", tf2::TimePointZero, tf2::durationFromSec(0.5));
            const auto pr = tags_->tfBuffer()->lookupTransform(
                ik_reference_frame_, "finger_right", tf2::TimePointZero, tf2::durationFromSec(0.5));
            esquerdo_lado_mais = (manip_task_execution::TagPerception::position(pl) - manip_task_execution::TagPerception::position(pr)).dot(eixo) > 0.0;
        } catch (const tf2::TransformException & ex) {
            // Sem TF: pela FK, dedo esquerdo no -X do TCP (URDF: junta 6 em x=-0.0252).
            Eigen::Vector3d p;
            Eigen::Matrix3d rot;
            manip_task_execution::forwardKinematics(q_baixo, manip_task_execution::ArmModel{}, p, rot);
            esquerdo_lado_mais = (-rot.col(0)).dot(eixo) > 0.0;
            RCLCPP_WARN(
                get_logger(), "[PP-AJUSTE] sem TF dos dedos (%s) - lado pela FK.", ex.what());
        }
        // O cubo escapou para +eixo (e > 0): empurra o dedo que esta' desse lado.
        const bool empurra_esquerdo = (e > 0.0) == esquerdo_lado_mais;
        RCLCPP_INFO(
            get_logger(),
            "[PP-AJUSTE] cubo %.1f mm %s: fecho primeiro o dedo %s (ate' %.3f), depois o %s (ate' %.3f); "
            "garra aberta em %.3f.",
            std::abs(e) * 1000.0,
            eixo_tag ? (e > 0.0 ? "mais perto da tag" : "mais longe da tag") :
            (e > 0.0 ? "de lado (+)" : "de lado (-)"),
            empurra_esquerdo ? "ESQUERDO (j6)" : "DIREITO (j7)", dedo_empurra,
            empurra_esquerdo ? "direito" : "esquerdo", dedo_apoio, aberto);
        publishStage(goal_handle, "pp_ajuste_empurrando");
        // Falha aqui e' esperada se o dedo trava no cubo encostado na parede
        // do furo (tolerancia do controlador): segue para abrir.
        if (!ppMoverDedos(
                gripper, empurra_esquerdo ? dedo_empurra : aberto,
                empurra_esquerdo ? aberto : dedo_empurra, "pp ajuste empurra"))
        {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] o dedo que empurra nao chegou ao alvo (travou no cubo?).");
        }
        if (!ppMoverDedos(
                gripper, empurra_esquerdo ? dedo_empurra : dedo_apoio,
                empurra_esquerdo ? dedo_apoio : dedo_empurra, "pp ajuste apoio"))
        {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] o dedo de apoio nao chegou ao alvo.");
        }
        publishStage(goal_handle, "pp_ajuste_soltando");
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_open");
        if (!motion_->planAndExecute(gripper, "pp ajuste abrir")) {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] a garra nao reabriu - subindo assim mesmo.");
        }
        if (cancellationRequested()) {
            return;
        }
        if (!motion_->moveToJoints(arm, q_pre, "pp ajuste sobe " + ctx.slot_frame)) {
            RCLCPP_WARN(get_logger(), "[PP-AJUSTE] nao subi depois do ajuste - recolhendo direto.");
            return;
        }
        if (empurroes + 1 >= max_empurroes) {
            RCLCPP_INFO(get_logger(), "[PP-AJUSTE] ajuste feito (%d empurrao(oes)); sigo sem olhar de novo.",
                empurroes + 1);
            return;
        }
    }
}
