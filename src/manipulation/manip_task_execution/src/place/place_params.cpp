// Construtor do place: declara os parametros (slots da mesa, superficie
// livre, pilha, PP, container, prateleira), cria a action /place_tag, os
// topicos e as pecas comuns (core/). reload*Parameters releem a cada goal o
// que pode mudar por `ros2 param set`.
#include "place_action_server.hpp"

PlaceActionServer::PlaceActionServer()
: Node("place_action_server")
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
        *this, cancelado, 10.0);
    effort_ = std::make_unique<manip_task_execution::GripperEffort>(*this, cancelado);
    status_ = std::make_unique<manip_task_execution::StatusPublishers>(
        *this, "/manip/place_active");

    const auto default_container_state_file = getDefaultContainerStatePath();
    container_state_file_ = this->declare_parameter<std::string>(
        "container_state_file",
        default_container_state_file);
    container_place_z_offset_ =
        this->declare_parameter<double>("container_place_z_offset", 0.1);
    // 2026-08-24 — EMPILHAR (pedido do operador: tag_7 em cima da tag_4).
    // PlaceTag.goal.stack_on = frame da tag BASE ja na mesa. O TCP vai a
    // (x, y) da base e z = z_base + stack_place_z_offset (altura do cubo
    // ~42 mm + folga de queda; CALIBRAR no robo), passando por uma
    // pre-pose stack_pre_lift_m acima e descendo na vertical; depois de
    // soltar sobe de volta. Escada de inclinacao como no pick (alcance).
    // Base nao vista / IK sem solucao -> place normal no table_pose
    // (stack_fallback_to_table) em vez de abortar com o bloco na garra.
    stack_place_z_offset_ =
        this->declare_parameter<double>("stack_place_z_offset", 0.05);
    // 2026-11-03 (operador: pilha em "escadinha", cada cubo 1-1,5 cm para
    // a FRENTE do robo = +x do base_link = +y do manip_base_link). O erro
    // e' constante por nivel (leitura da tag + cubo fora do centro da
    // garra), entao soma-se ao TCP um deslocamento fixo em manip_base_link
    // (+x direita, +y frente). A memoria e a verificacao continuam no
    // centro da base (sem o deslocamento). Pilha indo para tras: diminuir
    // o modulo; indo para o lado: ajustar o x.
    stack_place_x_offset_m_ =
        this->declare_parameter<double>("stack_place_x_offset_m", 0.0);
    stack_place_y_offset_m_ =
        this->declare_parameter<double>("stack_place_y_offset_m", 0.0);
    stack_pre_lift_m_ = this->declare_parameter<double>("stack_pre_lift_m", 0.02);
    // 2026-11-19 (operador: "faca o empilhar colocar sempre no mesmo
    // ponto, porem cada vez mais alto"): cubo sobre cubo mira o xy do
    // PRIMEIRO cubo da pilha (memoria 'stack:'), com z = topo dele + um
    // cubo por nivel ja' empilhado, em vez da leitura da tag do cubo de
    // baixo (que acumulava a escadinha). A leitura segue como conferencia:
    // discordou do ponto da memoria mais que stack_mesmo_ponto_max_desvio_m
    // (robo saiu e voltou / pilha mexida) -> vale a leitura. Lidos a cada
    // place; false = mira a tag do cubo de baixo, como antes.
    this->declare_parameter<bool>("stack_mesmo_ponto", true);
    this->declare_parameter<double>("stack_mesmo_ponto_max_desvio_m", 0.05);
    stack_fallback_to_table_ =
        this->declare_parameter<bool>("stack_fallback_to_table", true);
    stack_arrival_tolerance_m_ =
        this->declare_parameter<double>("stack_arrival_tolerance_m", 0.0);
    stack_tilt_ladder_deg_ = this->declare_parameter<std::vector<double>>(
        "stack_tilt_ladder_deg", std::vector<double>{15.0, 30.0});
    // Precisao da medida da base (2026-09-14): o alvo da pilha vinha de UMA
    // leitura de AprilTag. Agora vem da MEDIANA de varias leituras
    // DISTINTAS, colhidas depois que o braco parou. stack_tag_samples=0
    // volta ao comportamento antigo (uma leitura so).
    stack_tag_samples_ = this->declare_parameter<int>("stack_tag_samples", 5);
    stack_tag_dwell_ms_ = this->declare_parameter<int>("stack_tag_dwell_ms", 700);
    stack_tag_max_spread_m_ =
        this->declare_parameter<double>("stack_tag_max_spread_m", 0.02);
    // Tempo entre o braco chegar e a primeira leitura valer: cobre o
    // assentamento mecanico e a latencia de exposicao da camera. Era 300 ms
    // fixos na re-deteccao do TCP2 — curto para 15 fps.
    // 2026-11-26 (operador: mais velocidade): 600 -> 300 ms (paradas da PP/pilha); o arm_settle ja' espera o
    // braco parar e as leituras exigem quadro de depois da parada.
    stack_settle_ms_ = this->declare_parameter<int>("stack_settle_ms", 300);
    // 2026-11-03 (pedido do operador): EMPILHAR olhando a base ANTES de
    // pegar o bloco no container de bordo (garra vazia, nada na frente da
    // camera) e, logo depois de pegar, empilhar direto por essa leitura.
    // Ver preObserveStackBase. false = fluxo antigo (le com o bloco na
    // garra). stack_pre_observe_tcp2 = tambem chega perto (pre-ponto
    // TCP2) para a leitura de garra vazia.
    stack_observe_before_pick_ =
        this->declare_parameter<bool>("stack_observe_before_pick", true);
    stack_pre_observe_tcp2_ =
        this->declare_parameter<bool>("stack_pre_observe_tcp2", true);
    // 2026-11-19 (operador: "para empilhar em mesa de 5 ele coloca muito
    // errado, faca com que ele verifique melhor o ponto antes de
    // empilhar"): a leitura de perto era UMA so', de um pre-ponto mirado
    // pela leitura de longe — e longe x perto diferiam 2-5 cm (dz ate'
    // +46 mm, run_20261118_115655). Agora repete a olhada de perto,
    // re-mirando pela leitura nova, ate' duas leituras seguidas
    // concordarem (xy e z abaixo dos limites) ou acabar o numero de
    // olhadas (fica a ultima, com aviso). So' pilha: o slot da PP segue
    // com uma olhada. Lidos a cada place (ros2 param set vale na hora);
    // max_olhadas 1 = comportamento de antes.
    this->declare_parameter<int>("stack_pre_observe_max_olhadas", 3);
    this->declare_parameter<double>("stack_pre_observe_converge_xy_m", 0.008);
    this->declare_parameter<double>("stack_pre_observe_converge_z_m", 0.012);
    // 2026-10-21 - PILHA (formato 2026 da competicao): stack_on =
    // "tag_200" para o PRIMEIRO cubo da pilha (tag adesiva no tampo da
    // zona de empilhamento); os seguintes vem com stack_on = tag do cubo
    // anterior, como sempre. O no reconhece o tipo pelo id
    // (place_precision.hpp).
    // 2026-11-16 (branch mudanca_pp, decisao do operador): o encaixe na
    // mesa de precisao (slots 101..107, cavidade, furo) foi removido.
    stack_reference_tag_ids_ = this->declare_parameter<std::vector<int64_t>>(
        "stack_reference_tag_ids", std::vector<int64_t>{200});
    // 2026-11-16 (branch mudanca_pp) - MESA DE PRECISAO REFEITA DO ZERO
    // (pedido do operador). stack_on = tag de um slot (pp_slot_tag_ids)
    // vai para placeOnPpSlot: o braco chega POR TRAS e POR CIMA do furo em
    // paradas (pp_recuo_m antes do furo, pp_altura_m acima da soltura), em
    // cada uma o pp_furo_node mede pela camera quanto o cubo esta' fora do
    // centro do furo e o alvo e' recalculado; na ultima parada (em cima do
    // furo) corrige ate' pp_tolerancia_m e desce reto em z. Sem medida
    // (furo e tag fora da vista), desce reto de onde esta'.
    pp_slot_tag_ids_ = this->declare_parameter<std::vector<int64_t>>(
        "pp_slot_tag_ids", std::vector<int64_t>{101, 102, 103, 104, 105, 106, 107});
    // So' para apontar a 1a parada (o furo fica ~46 mm antes da tag): o
    // valor de verdade e' medido pela camera logo em seguida.
    pp_tag_ate_o_furo_m_ = this->declare_parameter<double>("pp_tag_ate_o_furo_m", 0.046);
    // Paradas. Com o cubo a >= 5,5 cm antes do furo a camera ve o furo
    // inteiro; em cima dele o cubo o tapa e vale a tag do slot + o vetor
    // tag->furo medido antes (quadros de 16/11).
    pp_recuo_m_ = this->declare_parameter<std::vector<double>>(
        "pp_recuo_m", std::vector<double>{0.060, 0.025, 0.0});
    pp_altura_m_ = this->declare_parameter<std::vector<double>>(
        "pp_altura_m", std::vector<double>{0.060, 0.040, 0.020});
    // Folga do furo: ~1,3 mm por lado (furo 45,0 x 44,2 mm, cubo 42).
    pp_tolerancia_m_ = this->declare_parameter<double>("pp_tolerancia_m", 0.001);
    pp_correcoes_max_ = this->declare_parameter<int>("pp_correcoes_max", 2);
    // A descida final vai da altura VISTA do fundo do cubo ate' isto abaixo
    // do tampo (o cubo entra no furo; fora dele, apoia e o braco cede).
    pp_entra_no_furo_m_ = this->declare_parameter<double>("pp_entra_no_furo_m", 0.005);
    // 2026-11-17 (pedido do operador): tag do slot a mais disto do eixo do
    // robo => a base anda de lado ANTES de pegar o bloco, para o place sair
    // alinhado com o slot (ver preObserveStackBase). 0 = desligado.
    pp_alinhar_base_m_ = this->declare_parameter<double>("pp_alinhar_base_m", 0.08);
    // 2026-11-26 (pedido do operador): AJUSTE do cubo depois de soltar na PP
    // ("nao tem problema o robo mexer na tag uma vez que ela foi posta").
    // Ver ppAjustarCubo. Lidos na hora do uso (ros2 param set vale ao vivo).
    this->declare_parameter<bool>("pp_ajuste_habilitado", true);
    // Centro do furo a partir do centro da tag do slot, na direcao do robo,
    // NA MEDIDA DA CAMERA (nao a da regua). Arena 2026-11-26 (fotos): ~55 mm.
    // 2026-11-28 (operador: "o ajuste esta sempre pro mesmo lado"): com 55 a
    // 1a olhada deu erro NEGATIVO nas 3 corridas do dia (-18.6, -13.6, -3.5 mm),
    // logo depois do place deixar o cubo no furo medido; a camera leu o cubo a
    // 74, 70 e 58 mm da tag (media 67 = 55 x ~1,22, a escala ja' conhecida das
    // distancias das tags). Com 55 ele sempre empurrava para a tag.
    this->declare_parameter<double>("pp_ajuste_tag_ate_o_furo_m", 0.067);
    // Erro (em cada eixo) ate' onde o cubo vale como "no furo" e NAO empurra.
    // 2026-11-26 (operador: "ele so' faz o ajuste caso a tag esteja 6 mm de
    // diferenca, mude para que quase sempre ele faca o ajuste"; "ele poe a tag
    // torta e nao esta corrigindo"): 6 -> 1 mm; depois (operador: "1mm de
    // tolerancia na pp e' muito pouco, coloque em 2mm"): 2 mm.
    this->declare_parameter<double>("pp_ajuste_tolerancia_m", 0.002);
    // Empurroes por place (cada eixo no maximo 1 vez; o 2o so' depois da
    // verificacao final, no OUTRO eixo). 2026-11-26: 2 -> 1 ("ajuste mais de uma
    // vez") e de volta a 2 ("na verificacao final [...] ajustar, principalmente
    // no outro eixo da tag"). Depois do ultimo empurrao nao volta a olhar.
    this->declare_parameter<int>("pp_ajuste_max", 2);
    // Dedos (manip_joint6/7; fechada 0.170, aberta -0.2265, toda aberta -0.994838).
    this->declare_parameter<double>("pp_ajuste_dedo_aberto", -0.994838);  // descer em volta do cubo (eixo tag<->furo)
    // Eixo de lado (ao longo da fileira): toda aberta bate nos blocos vizinhos
    // (operador 26/11: "nao consegue estar em full open"). = gripper_open.
    this->declare_parameter<double>("pp_ajuste_dedo_aberto_lado", -0.2265);
    this->declare_parameter<double>("pp_ajuste_dedo_empurra", 0.170);     // o que empurra (fecha mais)
    this->declare_parameter<double>("pp_ajuste_dedo_apoio", 0.0);         // o outro (fecha menos: nao re-pega)
    // Altura do TCP no empurrao = a da soltura + isto (sem o cubo o braco cede menos).
    this->declare_parameter<double>("pp_ajuste_z_extra_m", 0.0);
    this->declare_parameter<double>("pp_ajuste_pre_lift_m", 0.04);
    pp_medir_client_ = this->create_client<std_srvs::srv::Trigger>("/manip/pp_furo/medir");
    pp_slot_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/manip/pp_furo/slot", rclcpp::QoS(1).transient_local().reliable());
    // Tag de referencia (tag 200): fundo do cubo = tag + folga. Calibrar no robo.
    ref_drop_clearance_m_ = this->declare_parameter<double>("ref_drop_clearance_m", 0.005);
    // Verificacao apos soltar na pilha/referencia (tag do cubo solto, lida
    // de cima): xy e z dentro disso = ok; fora = re-pega e corrige UMA vez.
    // Calibrar no robo. (stack_arrival_tolerance_m continua sendo a
    // conferencia de CHEGADA por FK, desligada por default.)
    stack_verify_after_release_ =
        this->declare_parameter<bool>("stack_verify_after_release", true);
    stack_verify_xy_tolerance_m_ =
        this->declare_parameter<double>("stack_verify_xy_tolerance_m", 0.012);
    stack_verify_z_tolerance_m_ =
        this->declare_parameter<double>("stack_verify_z_tolerance_m", 0.012);
    // Alinha as faces do cubo carregado as da base pelo multiplo de 90
    // graus mais proximo do punho atual (false = computeWristForCubeYaw
    // de sempre, menor |q5|).
    stack_align_yaw_ = this->declare_parameter<bool>("stack_align_yaw", true);
    // Base da pilha nao vista (ocluida pelo cubo na garra / fora do
    // quadro): usa o ultimo registro 'stack:' da memoria de slots da WS.
    stack_memory_fallback_ = this->declare_parameter<bool>("stack_memory_fallback", true);
    // Altura maxima da pilha (cubos) so' para aviso; o alcance real quem
    // decide e' a IK (fila de alcance).
    stack_max_level_ = this->declare_parameter<int>("stack_max_level", 4);
    // Espera pela tag nas leituras de verificacao/memoria (ms): menor que
    // os 5 s da deteccao inicial. Calibrar no robo.
    precision_verify_timeout_ms_ =
        this->declare_parameter<int>("precision_verify_timeout_ms", 4000);
    // 2026-08-25 — CONTAINER POR COR na MESA (NAO confundir com os potes a
    // bordo container1..3 / container_state_store). PlaceTag.goal.
    // container_color = RED|BLUE. O container_detector publica os frames
    // ct_vermelho/ct_azul (centro no plano da BORDA, X = lado longo)
    // enquanto o place esta ativo; este no publica a cota da borda em
    // /manip/container_plane_z a partir da FK da pose nomeada da mesa.
    // Alvo do TCP = borda + cubo + folga (fundo do cubo 3 cm acima da
    // borda, decisao do operador). Nao visto / sem IK -> place normal.
    container_frame_red_ = this->declare_parameter<std::string>(
        "container_frame_red", "ct_vermelho");
    container_frame_blue_ = this->declare_parameter<std::string>(
        "container_frame_blue", "ct_azul");
    container_rim_height_m_ =
        this->declare_parameter<double>("container_rim_height_m", 0.07);
    container_drop_clearance_m_ =
        this->declare_parameter<double>("container_drop_clearance_m", 0.01);
    container_close_gripper_on_exit_ =
        this->declare_parameter<bool>("container_close_gripper_on_exit", true);
    // 2026-11-19 (operador: "as vezes ele acha o ponto nas laterais do
    // container e acaba derrubando/mexendo ele"): 0,03 -> 0,022. Com o
    // container de 0,170 e o cubo de 0,042 sobravam ~3,4 cm ate' a parede,
    // pouco para o erro do centro detectado + garra inclinada (15-30 graus
    // nas corridas de 18/11). 0,022 = dois cubos (o maximo por container
    // nas tasks_geradas4) quase encostados, +0,8 cm de folga por lado.
    // Lido a cada place: ajusta com o stack no ar por
    //   ros2 param set /place_action_server container_slot_offsets_long_m "[0.015, -0.015, 0.0]"
    container_slot_offsets_long_m_ = this->declare_parameter<std::vector<double>>(
        "container_slot_offsets_long_m", std::vector<double>{0.022, -0.022, 0.0});
    container_slot_offsets_short_m_ = this->declare_parameter<std::vector<double>>(
        "container_slot_offsets_short_m", std::vector<double>{0.0, 0.0, 0.0});
    // 2026-11-19 (operador: "para o ct, faca ele colocar o segundo bloco
    // aonde colocou o primeiro, mas um pouco mais alto. E para o primeiro
    // bloco sempre de prioridade para o ponto mais central possivel"):
    // 1o bloco = candidato de menor deslocamento (centro); os outros so' se
    // o centro nao tiver IK. Com bloco ja' solto no container (memoria de
    // slots): candidato mais PERTO dele e alvo +container_empilha_extra_z_m
    // por bloco ja' solto. false = regra antiga (o mais longe dos soltos).
    // Lidos a cada place.
    this->declare_parameter<bool>("container_empilha_no_primeiro", true);
    this->declare_parameter<double>("container_empilha_extra_z_m", 0.03);
    // 2026-11-25 (operador: "na mesa de 15 ele afunda o bloco no container,
    // na de 10 esta boa"): correcao de altura do alvo do container POR
    // MESA. A FK da pose Mesa15 da' o tampo so' 4,1 cm acima do da Mesa10
    // (deveria ser 5) e os logs mostram chegada 2,0-2,4 cm abaixo do alvo.
    // Casa pelo prefixo da table_pose ("Mesa15" vale para Mesa15.1/.2).
    // Listas paralelas; lidas a cada place (ros2 param set vale na hora).
    this->declare_parameter<std::vector<std::string>>(
        "container_z_extra_mesas", std::vector<std::string>{"Mesa15"});
    this->declare_parameter<std::vector<double>>(
        "container_z_extra_m", std::vector<double>{0.02});
    // 2026-11-26 (operador: "na mesa de 15 ele ta afundando na mesa" no
    // place no tampo): mesma correcao para o alvo do place por superficie
    // livre (tampo + cubo + surface_drop_clearance_m, folga 0). Mesmo
    // motivo: tampo da FK da Mesa15 ~0,9 cm baixo + braco chegando ~2 cm
    // abaixo. Listas paralelas; lidas a cada place.
    this->declare_parameter<std::vector<std::string>>(
        "surface_z_extra_mesas", std::vector<std::string>{"Mesa15"});
    this->declare_parameter<std::vector<double>>(
        "surface_z_extra_m", std::vector<double>{0.02});
    container_exit_gripper_position_ =
        this->declare_parameter<double>("container_exit_gripper_position", 0.170);
    cube_height_m_ = this->declare_parameter<double>("cube_height_m", 0.042);
    container_detect_timeout_sec_ =
        this->declare_parameter<double>("container_detect_timeout_sec", 3.0);
    container_arrival_tolerance_m_ =
        this->declare_parameter<double>("container_arrival_tolerance_m", 0.03);
    container_arrival_z_tolerance_m_ =
        this->declare_parameter<double>("container_arrival_z_tolerance_m", 0.06);
    container_tilt_ladder_deg_ = this->declare_parameter<std::vector<double>>(
        "container_tilt_ladder_deg", std::vector<double>{15.0, 30.0});
    container_fallback_to_table_ =
        this->declare_parameter<bool>("container_fallback_to_table", true);
    // 2026-08-28 (fila de alcance): container/pilha VISTOS mas sem IK em
    // nenhum candidato x inclinacao => com final_attempt=false o place sai
    // CEDO: devolve o cubo ao container de bordo (yaml continua occupied)
    // e responde unreachable=true com uma sugestao de deslocamento
    // lateral da base verificada pela mesma IK (reach_shift), SEM cair na
    // mesa. false = comportamento antigo (fallback silencioso na mesa).
    // Mesmos nomes/defaults do no de pick.
    unreachable_bailout_enabled_ = this->declare_parameter<bool>(
        "unreachable_bailout_enabled", true);
    // |dy| candidatos (m, base_footprint), crescentes; o piso do ESC nao
    // executa passos < ~0,10 m e o curso maximo e decisao do operador.
    unreachable_shift_candidates_m_ = this->declare_parameter<std::vector<double>>(
        "unreachable_shift_candidates_m",
        std::vector<double>{0.10, 0.15, 0.20, 0.25});
    // A base para um pouco antes do pedido: a busca testa o alvo com
    // esse desconto para nao sugerir um passo que fique 1 cm curto.
    unreachable_shift_margin_m_ = this->declare_parameter<double>(
        "unreachable_shift_margin_m", 0.02);
    container_plane_topic_ = this->declare_parameter<std::string>(
        "container_plane_topic", "/manip/container_plane_z");
    // Container fora do quadro de pegar_obj (mesa de 80 cm, camera a ~0,33 m
    // ve so' +-20 cm): procura tambem de tag_direita/tag_esquerda antes de
    // desistir (campo 25/08: bins cortados na borda sao rejeitados).
    // 2026-11-12 (operador: "identifique o container primeiro e depois
    // pegue o bloco, como no empilhar"): de garra vazia, em
    // pegar_obj, acha o container e resolve a IK ANTES de ir ao container
    // de bordo. Fora de alcance => fila de alcance sem pegar/devolver o
    // bloco (12/11: 2x 25 s pegando e devolvendo o bloco no WS_2).
    container_observe_before_pick_ =
        this->declare_parameter<bool>("container_observe_before_pick", true);
    container_search_lateral_ =
        this->declare_parameter<bool>("container_search_lateral", true);
    container_search_timeout_sec_ =
        this->declare_parameter<double>("container_search_timeout_sec", 1.5);
    skip_missing_place_tag_ =
        this->declare_parameter<bool>("skip_missing_place_tag", true);
    // 2026-08-31 (pedido do operador): EMPILHAR com a mesma pre-
    // aproximacao do pick — IK com o frame tcp2 (link5+0,30) como
    // ferramenta, re-deteccao da base dali, e so entao a descida.
    stack_pre_ik_tcp2_ = this->declare_parameter<bool>("place_pre_ik_tcp2", true);
    stack_pre_ik_tcp2_z_ = this->declare_parameter<double>("place_pre_ik_tcp2_z", 0.30);
    container_state_store_ =
        std::make_unique<manip_task_execution::ContainerStateStore>(container_state_file_);

    status_->active(false);
    // Cota (z em manip_base_link) da BORDA do container da mesa de
    // destino, para o container_detector fazer o ray-cast no plano certo.
    container_plane_z_pub_ = this->create_publisher<std_msgs::msg::Float64>(
        container_plane_topic_, rclcpp::QoS(1).transient_local().reliable());
    // 2026-08-28 (fila de alcance): deslocamento lateral ACUMULADO da base
    // desde o ultimo align_to_dock (+ = esquerda, base_footprint), que so
    // o dock_align_node publica (latched; zera a cada align_to_dock). A
    // memoria de slots e gravada no frame da pose de docking (offset 0):
    // ler = x + offset, gravar = x - offset (ver containerSlotCandidates,
    // addMemoryObstacles, recordSlotUsed). O yaml NUNCA e reescrito.
    base_shift_total_subscription_ =
        this->create_subscription<std_msgs::msg::Float64>(
            "/manip/base_shift_total",
            rclcpp::QoS(1).transient_local().reliable(),
            [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
                base_shift_total_.store(msg->data, std::memory_order_relaxed);
            });

    // 2026-08-12: entregar na prateleira exige um waypoint obrigatorio
    // (`pirocao`) antes e depois da pose de mesa — sem ele o braco bate
    // na estante. Mesmo vocabulario/parametro usados no no de pick.
    shelf_table_poses_ = this->declare_parameter<std::vector<std::string>>(
        "shelf_table_poses", std::vector<std::string>{"MesaSh"});
    // 2026-10-27 (pedido do operador): na prateleira o braco passa todo
    // esticado (pirocao) e treme a 3,0 rad/s. Os movimentos do place que
    // envolvem a prateleira (-> pirocao, -> MesaSh, volta ao pirocao)
    // rodam com estes fatores do MoveIt; 1.0 = velocidade normal. Lidos
    // a cada movimento (da para ajustar com ros2 param set no teste).
    this->declare_parameter<double>("shelf_velocity_scaling", 0.35);
    this->declare_parameter<double>("shelf_acceleration_scaling", 0.25);

    // Frame da base do braco — a IK custom trabalha nele (2026-08-17,
    // entrega em alvo TF pela IK propria). Espelho do
    // shelf_ik_reference_frame do no de pick.
    ik_reference_frame_ = this->declare_parameter<std::string>(
        "ik_reference_frame", "manip_base_link");

    // ---- Multi-place na mesa comum (2026-08-21) ----
    // Antes de soltar, olha a mesa e escolhe, entre as poses MesaX /
    // MesaX.1 / MesaX.2 do SRDF, a mais distante das tags presentes
    // (rulebook 5.1.3: o bloco e o robo nao podem tocar outros objetos
    // nem containers). Todos os slot_* sao relidos a cada goal
    // (reloadSlotParameters) para `ros2 param set` valer na arena.
    this->declare_parameter<bool>("slot_selection_enabled", true);
    this->declare_parameter<std::vector<std::string>>(
        "slot_table_poses",
        std::vector<std::string>{"Mesa0", "Mesa5", "Mesa10", "Mesa15"});
    this->declare_parameter<std::vector<std::string>>(
        "slot_selection_ws_prefixes", std::vector<std::string>{"WS"});
    // Frames que contam como obstaculo na mesa. Default = a lista de
    // manip_bringup/config/tags_36h11.yaml (o launch repassa a mesma).
    this->declare_parameter<std::vector<std::string>>(
        "slot_obstacle_tag_frames",
        std::vector<std::string>{
            "tag_1", "tag_2", "tag_3", "tag_4", "tag_5", "tag_6", "tag_7",
            "ct_10", "ct_11", "ct_12", "ct_13", "ct_14", "ct_15", "ct_16",
            "tag_20", "tag_21", "tag_22", "tag_23", "tag_24", "tag_25",
            "tag_26", "tag_27", "tag_28", "tag_42"});
    // 2026-11-26 (operador: mais velocidade): 1,0 -> 0,5 s de leitura das tags na mesa.
    this->declare_parameter<double>("slot_observe_dwell_sec", 0.5);
    this->declare_parameter<double>("slot_observe_max_dz_m", 0.15);
    this->declare_parameter<double>("slot_observe_min_radial_m", 0.10);
    // 0.07 centro a centro = 2,8 cm de vao entre cubos de 42 mm (o padrao
    // dos arbitros e 2 cm); 0.05 deixaria 0,8 cm.
    this->declare_parameter<double>("slot_min_clearance_m", 0.07);
    // Container 2B: 135 x 160 mm externos com a tag no fundo.
    this->declare_parameter<double>("slot_container_clearance_m", 0.13);
    this->declare_parameter<bool>("slot_memory_enabled", true);
    // TTL da memoria de slots (2026-10-19): 9 s era paliativo para a tag
    // duplicada (memoria + camera do MESMO bloco). Agora a memoria e'
    // deduplicada contra a camera e invalidada no pick/place
    // (removeTableSlotsForTag); o TTL so' protege contra registro orfao.
    this->declare_parameter<double>("slot_memory_ttl_sec", 600.0);
    // Escolha de slot por camera (place_table_slots.cpp; de volta em 2026-12-02).
    this->declare_parameter<std::vector<std::string>>(
        "slot_excluded_poses", std::vector<std::string>{});
    this->declare_parameter<double>("slot_margin_cap_m", 0.20);
    this->declare_parameter<double>("slot_tie_epsilon_m", 0.01);
    // Chegada no slot nomeado: o creep sob carga (~0.13 rad em j3) vale
    // ~2,6 cm; 4 cm separa "chegou" de "parou longe".
    this->declare_parameter<double>("slot_named_pose_error_m", 0.04);
    // Abaixo desta margem os corpos se sobrepoem; -1.0 = nunca recusar
    // (decisao do operador: "coloca no menos ruim"). Para nunca empilhar: -0.025.
    this->declare_parameter<double>("slot_overlap_refuse_margin_m", -1.0);
    reloadSlotParameters();
    RCLCPP_WARN(
        get_logger(),
        "[SLOT] slot_selection_enabled=%s (um `ros2 param set` vale so ate o no "
        "respawnar; kill-switch persistente = place_slot_selection:=false no launch)",
        slot_selection_enabled_ ? "true" : "false");

    // ---- SUPERFICIE LIVRE (2026-10-19) ----
    // O place em mesa comum deixa de escolher entre 3 poses fixas: a
    // RealSense do punho monta um mapa top-down do tampo (workstation_
    // surface_node: tampo livre / objeto / fora da mesa / nao visto) e o
    // surface_place_planner acha um ponto (x, y) que respeita o rulebook
    // 4.4 — 2 cm da borda e dos objetos, 10 cm da parede, dentro de
    // 20 cm da frente. A IK propria valida o ponto e o braco desce na
    // vertical a partir de uma pose de elevacao, como no container.
    // Sem o no de superficie no ar / mesa nao vista / sem espaco: cai nas
    // poses fixas (comportamento de 2026-08-21). Todos os surface_* sao
    // relidos a cada goal (ros2 param set vale na arena).
    this->declare_parameter<bool>("surface_place_enabled", true);
    // Poses de observacao, na ordem. A 1a "pegar_obj" nao move (o braco
    // ja esta la com o bloco). Com surface_observe_lazy, para na 1a vista
    // que ja da um plano completo (frente vista, candidato livre, paredes
    // declaradas com borda vista).
    this->declare_parameter<std::vector<std::string>>(
        "surface_observe_poses",
        std::vector<std::string>{"pegar_obj", "tag_direita", "tag_esquerda"});
    this->declare_parameter<bool>("surface_observe_lazy", true);
    // 2026-11-26 (operador: mais velocidade): 600 -> 300 ms; o braco ja' esperou PARAR (arm_settle) e as
    // grades/tags so' valem se forem de depois da parada.
    this->declare_parameter<int>("surface_observe_settle_ms", 300);
    this->declare_parameter<double>("surface_observe_timeout_sec", 5.0);
    this->declare_parameter<int>("surface_min_frames", 2);
    this->declare_parameter<std::string>(
        "surface_grid_topic", "/manip/workstation_surface/grid");
    this->declare_parameter<std::string>("surface_observe_topic", "/manip/surface_observe");
    this->declare_parameter<std::string>("surface_table_plane_topic", "/manip/table_plane_z");
    // Regras do rulebook (m).
    this->declare_parameter<double>("surface_cube_size_m", 0.041);
    this->declare_parameter<double>("surface_footprint_radius_m", 0.029);
    this->declare_parameter<double>("surface_edge_clearance_m", 0.02);
    this->declare_parameter<double>("surface_object_clearance_m", 0.02);
    this->declare_parameter<double>("surface_wall_clearance_m", 0.10);
    this->declare_parameter<double>("surface_zone_depth_m", 0.20);
    this->declare_parameter<double>("surface_safety_margin_m", 0.005);
    // Frente da mesa quando a camera nao a ve: o docking para com a face
    // da mesa a refine_desired_face_dist (0,38 m) do base_footprint e a
    // base do braco esta 0,217 m a frente => y ~ 0,163 em manip_base_link.
    this->declare_parameter<bool>("surface_front_fallback_enabled", true);
    this->declare_parameter<double>("surface_front_fallback_y_m", 0.163);
    // Frente pelo LiDAR: a face da mesa e' uma linha de pontos do /scan
    // perpendicular ao robo, logo a frente (y da borda do tampo = y da
    // face, +-1 cm). Mede na hora, independe do erro de docking. Vale
    // como fallback e como PRIOR para validar a frente vista pela camera.
    this->declare_parameter<bool>("surface_front_lidar_enabled", true);
    this->declare_parameter<double>("surface_front_lidar_half_width_m", 0.25);
    this->declare_parameter<double>("surface_front_lidar_max_dev_m", 0.12);
    this->declare_parameter<double>("surface_front_prior_tolerance_m", 0.06);
    // Como o prior entra (2026-10-21): "camera_first" (default) = a frente
    // ajustada pela camera vale com suporte e inclinacao <= 25 graus MESMO
    // longe do prior (na WS1, docado a 19,7 graus, o prior rejeitou a
    // frente real vista a 12 cm dele); "prior_gate" = comportamento antigo.
    this->declare_parameter<std::string>("surface_front_prior_mode", "camera_first");
    // Grade SO' POR COR do no de superficie (votos sem a profundidade):
    // quando as vistas dao 0 candidatos com a grade com profundidade, o
    // place replaneja UMA vez com ela antes de cair nas poses fixas.
    this->declare_parameter<std::string>(
        "surface_grid_color_topic", "/manip/workstation_surface/grid_color");
    this->declare_parameter<bool>("surface_replan_color_enabled", true);
    // Ilhas de "fora da mesa" cercadas por tampo com menos que isto de
    // celulas (1 cm cada; 150 = 1,5 dm2) viram desconhecido antes das
    // bordas/distancias (profundidade ruim). 0 desliga.
    this->declare_parameter<int>("surface_island_max_cells", 150);
    // Paredes: do goal (wall_sides, via ws_walls do mapa) ou deste default.
    this->declare_parameter<std::string>("surface_wall_sides_default", "");
    this->declare_parameter<std::string>("surface_scan_topic", "/scan");
    // Aproximacao: escada de inclinacao (0 primeiro), elevacao antes da
    // descida vertical, tolerancia de chegada (xy decide; z afunda ~2,5 cm
    // com o braco estendido, por isso propria), candidatos testados na IK.
    this->declare_parameter<std::vector<double>>(
        "surface_tilt_ladder_deg", std::vector<double>{15.0, 30.0});
    this->declare_parameter<double>("surface_pre_lift_m", 0.05);
    this->declare_parameter<double>("surface_drop_clearance_m", 0.0);
    this->declare_parameter<double>("surface_arrival_xy_tolerance_m", 0.02);
    this->declare_parameter<double>("surface_arrival_z_tolerance_m", 0.06);
    this->declare_parameter<int>("surface_max_ik_candidates", 12);
    this->declare_parameter<double>("surface_candidate_spacing_m", 0.02);
    this->declare_parameter<double>("surface_max_reach_radius_m", 0.45);
    // Pesos da pontuacao (ver SurfacePlannerOptions).
    this->declare_parameter<double>("surface_weight_obstacle", 1.0);
    this->declare_parameter<double>("surface_weight_edge", 0.5);
    this->declare_parameter<double>("surface_weight_preferred", 0.6);
    this->declare_parameter<double>("surface_clearance_cap_m", 0.06);
    // Folga desejada ate os outros blocos/containers (2026-11-05): a
    // nota cai forte abaixo dela (2 cm do rulebook seguem como minimo
    // duro). "folga obj" do log = do centro do bloco que vai ser solto
    // (circulo de 2,9 cm) ate o objeto: 6 cm ~ 7 cm entre as faces.
    this->declare_parameter<double>("surface_desired_object_clearance_m", 0.06);
    this->declare_parameter<double>("surface_weight_below_desired", 5.0);
    reloadSurfaceParameters();
    surface_grid_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        surface_grid_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(surface_mutex_);
            latest_surface_grid_ = msg;
            ++surface_grid_count_;
        });
    surface_grid_color_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        surface_grid_color_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(surface_mutex_);
            latest_surface_grid_color_ = msg;
        });
    surface_observe_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        surface_observe_topic_, rclcpp::QoS(1).transient_local().reliable());
    publishSurfaceObserve(false);
    table_plane_z_pub_ = this->create_publisher<std_msgs::msg::Float64>(
        surface_table_plane_topic_, rclcpp::QoS(1).transient_local().reliable());
    // 2026-11-26 (operador: "quando ele ve o lugar da mesa para largar o objeto,
    // tem como ele definir a altura nisso? em algumas mesas ele ta colocando muito
    // alto e em outra ele ta afundando a garra"): ALTURA DO TAMPO medida pela
    // camera no docking (dock_align, plano do tampo - plano do chao, latched;
    // NaN no inicio de cada docking). Ver surfaceTabletopZ.
    this->declare_parameter<bool>("surface_usar_altura_medida", true);
    // Somado ao alvo quando a altura e' a MEDIDA: o braco cede 7-13 mm com o
    // cubo (16/11), e a pose ensinada ja' embutia isso; a medida nao.
    this->declare_parameter<double>("surface_altura_medida_extra_m", 0.01);
    // Medida mais longe que isto da pose ensinada = desconfia e usa a pose.
    this->declare_parameter<double>("surface_altura_medida_max_diff_m", 0.06);
    this->declare_parameter<std::string>("surface_floor_frame", "base_footprint");
    table_height_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/dock_align/table_height", rclcpp::QoS(1).transient_local().reliable(),
        [this](std_msgs::msg::Float64::ConstSharedPtr m) {
            measured_table_h_.store(m->data);
        });
    scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        surface_scan_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(surface_mutex_);
            latest_scan_ = msg;
        });
    RCLCPP_WARN(
        get_logger(),
        "[SUPERFICIE] surface_place_enabled=%s (grade em %s; poses %zu)",
        surface_place_enabled_ ? "true" : "false", surface_grid_topic_.c_str(),
        surface_observe_poses_.size());

    action_server_ =
        rclcpp_action::create_server<PlaceTag>(
            this,
            "/place_tag",

            std::bind(
                &PlaceActionServer::handle_goal,
                this,
                std::placeholders::_1,
                std::placeholders::_2),

            std::bind(
                &PlaceActionServer::handle_cancel,
                this,
                std::placeholders::_1),

            std::bind(
                &PlaceActionServer::handle_accepted,
                this,
                std::placeholders::_1));
}

std::string PlaceActionServer::getDefaultContainerStatePath()
{
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
        return std::string(home) + "/.config/caramelo/container_states.yaml";
    }
    return "container_states.yaml";
}

void PlaceActionServer::reloadSlotParameters()
{
    slot_selection_enabled_ = this->get_parameter("slot_selection_enabled").as_bool();
    slot_table_poses_ = this->get_parameter("slot_table_poses").as_string_array();
    slot_selection_ws_prefixes_ =
        this->get_parameter("slot_selection_ws_prefixes").as_string_array();
    slot_obstacle_tag_frames_ =
        this->get_parameter("slot_obstacle_tag_frames").as_string_array();
    slot_observe_dwell_sec_ = this->get_parameter("slot_observe_dwell_sec").as_double();
    slot_observe_max_dz_m_ = this->get_parameter("slot_observe_max_dz_m").as_double();
    slot_observe_min_radial_m_ =
        this->get_parameter("slot_observe_min_radial_m").as_double();
    slot_min_clearance_m_ = this->get_parameter("slot_min_clearance_m").as_double();
    slot_container_clearance_m_ =
        this->get_parameter("slot_container_clearance_m").as_double();
    slot_memory_enabled_ = this->get_parameter("slot_memory_enabled").as_bool();
    slot_memory_ttl_sec_ = this->get_parameter("slot_memory_ttl_sec").as_double();
    slot_excluded_poses_ = this->get_parameter("slot_excluded_poses").as_string_array();
    slot_margin_cap_m_ = this->get_parameter("slot_margin_cap_m").as_double();
    slot_tie_epsilon_m_ = this->get_parameter("slot_tie_epsilon_m").as_double();
    slot_named_pose_error_m_ = this->get_parameter("slot_named_pose_error_m").as_double();
    slot_overlap_refuse_margin_m_ =
        this->get_parameter("slot_overlap_refuse_margin_m").as_double();
}

void PlaceActionServer::reloadSurfaceParameters()
{
    surface_place_enabled_ = this->get_parameter("surface_place_enabled").as_bool();
    surface_observe_poses_ = this->get_parameter("surface_observe_poses").as_string_array();
    surface_observe_lazy_ = this->get_parameter("surface_observe_lazy").as_bool();
    surface_observe_settle_ms_ = static_cast<int>(this->get_parameter("surface_observe_settle_ms").as_int());
    surface_observe_timeout_sec_ = this->get_parameter("surface_observe_timeout_sec").as_double();
    surface_min_frames_ = static_cast<int>(this->get_parameter("surface_min_frames").as_int());
    surface_grid_topic_ = this->get_parameter("surface_grid_topic").as_string();
    surface_observe_topic_ = this->get_parameter("surface_observe_topic").as_string();
    surface_table_plane_topic_ = this->get_parameter("surface_table_plane_topic").as_string();
    surface_cube_size_m_ = this->get_parameter("surface_cube_size_m").as_double();
    surface_footprint_radius_m_ = this->get_parameter("surface_footprint_radius_m").as_double();
    surface_edge_clearance_m_ = this->get_parameter("surface_edge_clearance_m").as_double();
    surface_object_clearance_m_ = this->get_parameter("surface_object_clearance_m").as_double();
    surface_wall_clearance_m_ = this->get_parameter("surface_wall_clearance_m").as_double();
    surface_zone_depth_m_ = this->get_parameter("surface_zone_depth_m").as_double();
    surface_safety_margin_m_ = this->get_parameter("surface_safety_margin_m").as_double();
    surface_front_fallback_enabled_ = this->get_parameter("surface_front_fallback_enabled").as_bool();
    surface_front_fallback_y_m_ = this->get_parameter("surface_front_fallback_y_m").as_double();
    surface_wall_sides_default_ = this->get_parameter("surface_wall_sides_default").as_string();
    surface_front_lidar_enabled_ = this->get_parameter("surface_front_lidar_enabled").as_bool();
    surface_front_lidar_half_width_m_ = this->get_parameter("surface_front_lidar_half_width_m").as_double();
    surface_front_lidar_max_dev_m_ = this->get_parameter("surface_front_lidar_max_dev_m").as_double();
    surface_front_prior_tolerance_m_ = this->get_parameter("surface_front_prior_tolerance_m").as_double();
    surface_scan_topic_ = this->get_parameter("surface_scan_topic").as_string();
    surface_tilt_ladder_deg_ = this->get_parameter("surface_tilt_ladder_deg").as_double_array();
    surface_pre_lift_m_ = this->get_parameter("surface_pre_lift_m").as_double();
    surface_drop_clearance_m_ = this->get_parameter("surface_drop_clearance_m").as_double();
    surface_arrival_xy_tolerance_m_ = this->get_parameter("surface_arrival_xy_tolerance_m").as_double();
    surface_arrival_z_tolerance_m_ = this->get_parameter("surface_arrival_z_tolerance_m").as_double();
    surface_max_ik_candidates_ = static_cast<int>(this->get_parameter("surface_max_ik_candidates").as_int());
    surface_candidate_spacing_m_ = this->get_parameter("surface_candidate_spacing_m").as_double();
    surface_max_reach_radius_m_ = this->get_parameter("surface_max_reach_radius_m").as_double();
    surface_weight_obstacle_ = this->get_parameter("surface_weight_obstacle").as_double();
    surface_weight_edge_ = this->get_parameter("surface_weight_edge").as_double();
    surface_weight_preferred_ = this->get_parameter("surface_weight_preferred").as_double();
    surface_clearance_cap_m_ = this->get_parameter("surface_clearance_cap_m").as_double();
    surface_desired_object_clearance_m_ =
        this->get_parameter("surface_desired_object_clearance_m").as_double();
    surface_weight_below_desired_ = this->get_parameter("surface_weight_below_desired").as_double();
    surface_front_prior_mode_ = this->get_parameter("surface_front_prior_mode").as_string();
    surface_grid_color_topic_ = this->get_parameter("surface_grid_color_topic").as_string();
    surface_replan_color_enabled_ = this->get_parameter("surface_replan_color_enabled").as_bool();
    surface_island_max_cells_ = static_cast<int>(this->get_parameter("surface_island_max_cells").as_int());
}
