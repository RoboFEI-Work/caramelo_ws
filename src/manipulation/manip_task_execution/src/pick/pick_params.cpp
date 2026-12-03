// Construtor do pick: declara os parametros, cria o server da action
// /pick_tag, o TF, os MoveGroupInterface e as pecas comuns (core/). Tambem a
// escada de inclinacao da mesa e a configuracao do grupo do braco.
#include "pick_action_server.hpp"

PickActionServer::PickActionServer()
: Node("pick_action_server")
{
    const auto lock_file = this->declare_parameter<std::string>(
        "manipulator_lock_file",
        "/tmp/caramelo_manip_action.lock");
    execution_lock_ =
        std::make_unique<manip_task_execution::ManipulatorExecutionLock>(lock_file);
    if (!execution_lock_->valid()) {
        throw std::runtime_error(
            "Falha ao abrir o arquivo de lock do manipulador '" + lock_file + "': " +
            execution_lock_->error());
    }

    // 2026-12-02 (limpeza): movimento, tags, esforco da garra e status (core/).
    const auto cancelado = [this]() {return cancellationRequested();};
    motion_ = std::make_unique<manip_task_execution::ArmMotion>(*this, cancelado);
    tags_ = std::make_unique<manip_task_execution::TagPerception>(
        *this, cancelado, 120.0);
    effort_ = std::make_unique<manip_task_execution::GripperEffort>(*this, cancelado);
    status_ = std::make_unique<manip_task_execution::StatusPublishers>(
        *this, "/manip/pick_active");

    const auto default_container_state_file = getDefaultContainerStatePath();
    container_state_file_ = this->declare_parameter<std::string>(
        "container_state_file",
        default_container_state_file);
    const bool reset_container_states_on_start =
        this->declare_parameter<bool>("reset_container_states_on_start", false);
    container_state_store_ =
        std::make_unique<manip_task_execution::ContainerStateStore>(container_state_file_);
    if (reset_container_states_on_start) {
        std::string reset_error;
        if (!container_state_store_->resetAllEmpty(
                {"container1", "container2", "container3"},
                &reset_error)) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Falha ao resetar o arquivo de estado dos containers %s: %s",
                container_state_file_.c_str(),
                reset_error.c_str());
        } else {
            RCLCPP_INFO(
                this->get_logger(),
                "Arquivo de estado dos containers resetado (todos vazios): %s",
                container_state_file_.c_str());
        }
    }

    // Item 3.10 (gate da percepcao): com a camera desligada fora do
    // pick/place, o 1o frame demora ~2,6s a voltar e o estagio
    // detecting_tag so espera 900ms — sem esta sonda toda pega comecaria
    // gastando uma varredura a toa. Contador de camera_info (mensagem
    // minuscula, mesma taxa do color) = "a camera esta entregando frame".
    // Erro maximo aceito entre a pose pedida e onde a ponta realmente
    // parou (verifyTcpArrival). 0 desliga a checagem.
    max_pose_error_m_ = this->declare_parameter<double>(
        "max_pose_error_m", 0.025);

    // Prateleira: quais table_pose disparam a sequencia de shelf. Fica em
    // parametro para nao espalhar string magica pelo codigo e para dar
    // conta de mais de uma altura de prateleira no futuro.
    shelf_table_poses_ = this->declare_parameter<std::vector<std::string>>(
        "shelf_table_poses", std::vector<std::string>{"MesaSh"});
    // 2026-11-28 (operador): estacoes (ws do goal) com a fase 1 mais baixa.
    shelf_fase1_baixa_ws_ = this->declare_parameter<std::vector<std::string>>(
        "shelf_fase1_baixa_ws", std::vector<std::string>{"SH_1"});
    // 2026-11-29 (operador: "na shelf ele precisa ficar 8cm mais distante pro
    // pick [...] precisa dar um pouco de re"): antes do pick da shelf a base
    // recua ate' a distancia do docking + recuo_pick_shelf_m (dock_align_node).
    // O place da shelf continua na distancia do docking. false = nao chama.
    this->declare_parameter<bool>("shelf_recuar_antes_do_pick", true);
    recuo_pick_shelf_client_ =
        this->create_client<std_srvs::srv::Trigger>("/recuar_para_pick_shelf");
    // Frame da base do braco — a IK propria trabalha nele, e entre ele e o
    // base_footprint ha translacao E um yaw de -1.57. Desde 2026-08-17 a
    // MESA COMUM tambem usa este frame (tentativas 1-2 do ladder custom);
    // o nome ficou por compatibilidade com launches salvos.
    shelf_ik_reference_frame_ = this->declare_parameter<std::string>(
        "shelf_ik_reference_frame", "manip_base_link");
    // 2026-08-24 (pedido do operador: "sempre pegar por cima"): a pegada
    // top-down ESTRITA so alcanca ~0,365 m de raio (z ~0,04). Antes de
    // desistir do "por cima", cada tentativa custom tenta a ferramenta
    // inclinada (graus a partir da vertical, radialmente para fora) nesta
    // escada: 0 e depois cada valor abaixo. Vazio = so 0. 2026-08-28: e
    // a UNICA escada da mesa comum (nao ha mais pega frontal) e tambem a
    // que a busca de deslocamento da base usa (ver unreachable_*).
    table_down_tilt_ladder_deg_ = this->declare_parameter<std::vector<double>>(
        "table_down_tilt_ladder_deg", std::vector<double>{15.0, 30.0});
    // 2026-08-28 (fila de alcance): alvo VISTO mas sem IK em nenhuma
    // inclinacao => com final_attempt=false o pick sai CEDO (sem
    // tentativas 2/3 nem varredura) devolvendo unreachable=true e uma
    // sugestao de deslocamento lateral da base verificada pela mesma IK
    // (reach_shift). false = comportamento antigo (escada completa).
    unreachable_bailout_enabled_ = this->declare_parameter<bool>(
        "unreachable_bailout_enabled", true);
    // |dy| candidatos (m, base_footprint), crescentes; o piso do ESC nao
    // executa passos < ~0,10 m e o curso maximo e decisao do operador.
    unreachable_shift_candidates_m_ = this->declare_parameter<std::vector<double>>(
        "unreachable_shift_candidates_m",
        std::vector<double>{0.10, 0.15, 0.20, 0.25});
    // A base para um pouco antes do pedido: a busca testa o alvo com
    // esse desconto para nao sugerir um passo que fique 1 cm curto.
    // 2026-08-29 (pedido do operador): a camera erra o ponto da tag quando
    // ela esta longe. Na pega por cima: gira SO a j1 (camera apontada para
    // a tag), re-detecta a tag e recalcula a IK UMA vez, e so entao desce
    // o resto das juntas.
    recompute_ik_after_j1_ = this->declare_parameter<bool>("pick_recompute_ik_after_j1", true);
    recompute_ik_settle_ms_ = this->declare_parameter<int>("pick_recompute_ik_settle_ms", 300);
    // 2026-08-29 (pedido do operador): ao CHEGAR em pegar_obj na sequencia
    // de pick a garra vai para a pose larga do SRDF (gripper_full_open).
    // Vazio = desliga (fica so' o gripper_open de antes do movimento).
    // 2026-11-16 (pedido do operador): desligado por padrao: garra larga
    // so' no home, ao empilhar e ao olhar o container da mesa.
    start_gripper_pose_ = this->declare_parameter<std::string>(
        "pick_gripper_pose_at_pegar_obj", "");
    // 2026-08-29 (pedido do operador): com o bloco preso, subir na
    // VERTICAL (mesmo x,y) antes de recolher para pegar_obj. 0 = desliga.
    lift_after_grasp_m_ = this->declare_parameter<double>("pick_lift_after_grasp_m", 0.05);
    // 2026-08-31 (pedido do operador: apos os picks falharem no robo,
    // "volte as mudancas da IK"): apontar a j1 pela TF velha e o
    // alinhamento so-j1 voltam DESLIGADOS por default — o fluxo de pega
    // e' o validado ao vivo em 29/08 (alinhamento pelas poses
    // tag_esquerda/direita/cima + varredura). Religaveis por parametro.
    point_j1_at_stale_tag_ = this->declare_parameter<bool>("pick_point_j1_at_stale_tag", false);
    // 2026-11-29 (operador: "caso ele nao veja a tag em ws normal ele procurar
    // igual ele faz quando pega a sequencia das tags na amt"): mesa comum sem a
    // tag em pegar_obj olha por estas poses (as mesmas do amt1_look_poses do
    // executor). Vazio = varredura antiga da j1. Lido na hora do uso.
    this->declare_parameter<std::vector<std::string>>(
        "pick_busca_poses", std::vector<std::string>{"tag_esquerda", "tag_direita", "pegar_obj"});
    stale_tag_point_max_age_s_ = this->declare_parameter<double>("pick_stale_tag_point_max_age_s", 110.0);
    align_j1_only_ = this->declare_parameter<bool>("pick_align_j1_only", false);
    // 2026-08-31 (pedido do operador): antes de pegar, resolver a IK com
    // o TCP2 como ferramenta (frame tcp2 do URDF: link5 + 0,30 m no eixo
    // da ferramenta, vs 0,17 do tcp) — o braco para com a garra ~13 cm
    // ANTES do alvo, re-detecta a tag dali, e so entao a IK normal (tcp)
    // desce e pega. So mesa comum; falha do pre-ponto nao e' fatal.
    pre_ik_tcp2_ = this->declare_parameter<bool>("pick_pre_ik_tcp2", true);
    pre_ik_tcp2_z_ = this->declare_parameter<double>("pick_pre_ik_tcp2_z", 0.30);
    j1_point_max_abs_rad_ = this->declare_parameter<double>("pick_j1_point_max_abs_deg", 75.0) * M_PI / 180.0;
    if (stale_tag_point_max_age_s_ > this->get_parameter("tf_cache_sec").as_double() - 5.0) {
        RCLCPP_WARN(
            this->get_logger(),
            "pick_stale_tag_point_max_age_s %.0f > tf_cache_sec %.0f - 5: limitando a %.0f s (o buffer TF nao guarda mais que isso).",
            stale_tag_point_max_age_s_, this->get_parameter("tf_cache_sec").as_double(), std::max(0.0, this->get_parameter("tf_cache_sec").as_double() - 5.0));
        stale_tag_point_max_age_s_ = std::max(0.0, this->get_parameter("tf_cache_sec").as_double() - 5.0);
    }
    unreachable_shift_margin_m_ = this->declare_parameter<double>(
        "unreachable_shift_margin_m", 0.02);
    // 2026-11-18 (operador: "na shelf, objeto muito perto nem sempre pega"):
    // a junta 3 PARA em ~2,17 rad (batente do servo) e a IK de 45 graus pedia
    // ate' 2,32 para alvos a y <= 0,37 m (garra fechava no vazio). A IK da
    // shelf respeita shelf_j3_max; sem solucao a 45 graus, o fallback "J4
    // livre" (ligado) resolve a posicao com a ferramenta 3-8 graus fora dos 45.
    shelf_j3_max_ = this->declare_parameter<double>("shelf_j3_max", 2.16);
    // 2026-11-19 (pedido do operador: "tem que sair direto de pegar_obj_sh
    // e ir pra pre_container"): com o bloco vindo da estante o recuo volta
    // a pegar_obj_sh e dali vai ao pre_container num movimento SO'. Antes
    // o transporte recolhia j2..j5 com a j1 parada (pose intermediaria
    // parecida com pegar_obj: j1 1,57 / j2 0 / j3 1,08 / j4 1,82) e so'
    // depois girava a j1. (Substitui a mudanca de 2026-11-18, que parava
    // na fase 1 e pulava pegar_obj_sh: nao era o pedido.) Lido na hora do
    // uso; volta ao movimento em duas etapas sem relancar com
    //   ros2 param set /pick_action_server shelf_pre_container_direto false
    this->declare_parameter<bool>("shelf_pre_container_direto", true);
    shelf_j4_free_ = this->declare_parameter<bool>("shelf_j4_free", true);
    shelf_free_max_dev_deg_ = this->declare_parameter<double>(
        "shelf_free_max_dev_deg", 30.0);
    shelf_free_j2_max_ = this->declare_parameter<double>(
        "shelf_free_j2_max", 1.2);
    // 2026-08-24 (pedido do operador: "na shelf, pegar com o bottom, nao
    // muda a fase 1"): inclinacao da ferramenta na PEGADA (fase 2), em
    // graus a partir da vertical. 45 (default) = comportamento validado em
    // 15/08 (fase 2 com a mesma solucao da fase 1); 0 = "bottom" (para
    // baixo, igual a mesa) — testado so em simulacao, operador voltou a 45.
    // A fase 1 usa SEMPRE a solucao de 45 graus (j2=0, j3 fixo, J4 dela).
    shelf_grasp_tilt_deg_ = this->declare_parameter<double>(
        "shelf_grasp_tilt_deg", 45.0);
    // Pre-pega acima do bloco na pegada "bottom" (m; 0 = desligado). Ver
    // approachShelfTarget. Sobe o punho em mais esse tanto: conferir a
    // folga ate a prateleira de cima.
    shelf_bottom_pre_lift_m_ = this->declare_parameter<double>(
        "shelf_bottom_pre_lift_m", 0.03);
    // 2026-11-12 (pedido do operador): na shelf, alinhar o ROBO INTEIRO
    // com a tag antes de pegar — com a tag muito de lado a j1 entra de
    // vies no vao e a pega falha. Tag mais de X m de lado (x em
    // manip_base_link) => o pick sai cedo como "fora de alcance" com a
    // sugestao -x e a fila de alcance (ReachQueue, prefixo SH) desloca a
    // base (passo minimo 0,10 m) e repete o pick. 0 = desligado.
    shelf_align_max_lateral_m_ = this->declare_parameter<double>(
        "shelf_align_max_lateral_m", 0.07);
    // 2026-08-24 (pedido do operador): FASE 3 da shelf — depois da fase 2,
    // J3 e J4 giram estes deltas (graus) num unico movimento e ai a garra
    // fecha. Independe da pose do bloco. Pedido final: J4 +15, J3 -15
    // (q2+q3+q4 fica igual = mesma inclinacao da ferramenta; o cotovelo
    // recua e o punho compensa). Ambos 0 = desligado.
    shelf_phase3_j4_delta_deg_ = this->declare_parameter<double>(
        "shelf_phase3_j4_delta_deg", 0.0);
    shelf_phase3_j3_delta_deg_ = this->declare_parameter<double>(
        "shelf_phase3_j3_delta_deg", 0.0);
    grasp_retry_attempts_ =
        this->declare_parameter<int>("grasp_retry_attempts", 2);
    skip_failed_pick_after_retries_ =
        this->declare_parameter<bool>("skip_failed_pick_after_retries", true);

    action_server_ =
        rclcpp_action::create_server<PickTag>(
        this,
        "/pick_tag",
        std::bind(
            &PickActionServer::handle_goal,
            this,
            std::placeholders::_1,
            std::placeholders::_2),
        std::bind(
            &PickActionServer::handle_cancel,
            this,
            std::placeholders::_1),
        std::bind(
            &PickActionServer::handle_accepted,
            this,
            std::placeholders::_1));
}

std::string PickActionServer::getDefaultContainerStatePath()
{
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
        return std::string(home) + "/.config/caramelo/container_states.yaml";
    }
    return "container_states.yaml";
}

/// Escada de inclinacao da mesa comum em radianos: 0 (vertical estrita)
/// e depois cada valor valido de table_down_tilt_ladder_deg. E a mesma
/// lista que a busca de deslocamento da base (reach_shift) testa.
std::vector<double> PickActionServer::tableDownTiltsRad() const
{
    return manip_task_execution::tiltLadderRad(table_down_tilt_ladder_deg_);
}

void PickActionServer::configureArmInterface(const std::shared_ptr<MoveGroupInterface> & arm)
{
    arm->setPoseReferenceFrame("base_footprint");
    arm->setPlanningTime(15.0);
    arm->setNumPlanningAttempts(20);
    arm->setMaxVelocityScalingFactor(1.0);
    arm->setMaxAccelerationScalingFactor(1.0);
}

auto PickActionServer::createArmInterface() -> std::shared_ptr<MoveGroupInterface>
{
    auto arm = motion_->interfaceFor("arm");
    if (arm) {
        configureArmInterface(arm);
    }
    return arm;
}
