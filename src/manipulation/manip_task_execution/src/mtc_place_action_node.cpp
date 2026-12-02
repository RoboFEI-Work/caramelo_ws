// mtc_place_action_node: servidor da action /place_tag (my_robot_msgs/PlaceTag),
// no place_action_server: retira do container de bordo o bloco da tag pedida e
// solta no destino: slot nomeado (MesaX.N, memoria de slots usados por WS),
// pilha sobre outra tag (stack_on), container por cor (ct_vermelho/ct_azul),
// superficie livre (grade do workstation_surface_node + surface_place_planner),
// ou pilha sobre a tag de referencia (stack_on = tag 200), com verificacao
// pela tag do cubo apos soltar (place_precision, 2026-10-21). O encaixe na
// mesa de precisao foi removido em 2026-11-16 (branch mudanca_pp).
// Alvo fora de alcance => devolve o bloco ao container e responde
// unreachable + suggested_base_shift_m (quem move a base e o manip_bt).
// Apesar do prefixo 'mtc', nao usa MoveIt Task Constructor: move o braco pelo
// MoveGroupInterface. Estado em container_state_file (yaml) e flock em
// manipulator_lock_file. Sobe pelo manip_stack.launch.py (use_pick_place).
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <future>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <algorithm>
#include <limits>
#include <array>
#include <map>
#include <vector>

#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif

#include "manip_task_execution/arm_settle.hpp"
#include "manip_task_execution/container_state_store.hpp"
#include "manip_task_execution/custom_ik.hpp"
#include "manip_task_execution/manipulator_execution_lock.hpp"
#include "manip_task_execution/place_precision.hpp"
#include "manip_task_execution/reach_shift.hpp"
#include "manip_task_execution/surface_place_planner.hpp"
#include "my_robot_msgs/action/place_tag.hpp"

class PlaceActionServer : public rclcpp::Node
{
public:

    using PlaceTag =
        my_robot_msgs::action::PlaceTag;

    using GoalHandlePlaceTag =
        rclcpp_action::ServerGoalHandle<PlaceTag>;

    using MoveGroupInterface =
        moveit::planning_interface::MoveGroupInterface;

    PlaceActionServer()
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

        // Mesma protecao do pick: tag precisa ter sido vista AGORA (TF velha
        // com robo/braco movido = alvo fantasma; tambem evitaria que uma tag
        // velha "fingisse presenca" no skip_missing_place_tag).
        max_tag_age_sec_ = this->declare_parameter<double>("max_tag_age_sec", 1.0);
        // 2026-10-27: espera o braco ASSENTAR apos cada execucao do MoveIt
        // (post_move_settle_window_s = 0 desliga). Ver arm_settle.hpp.
        settle_params_ = manip_task_execution::declareArmSettleParams(*this);
        joint_cache_ = std::make_unique<manip_task_execution::JointStateCache>(*this);
        // 2026-11-26: garra abrindo NO CAMINHO (grupo arm_with_gripper). false = abre e depois move.
        this->declare_parameter<bool>("usar_arm_with_gripper", true);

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
        // 2026-11-03 (operador: "empilha, depois verifica, mexe e derruba
        // tudo"): a leitura de perto do cubo solto erra o z em +13..+41 mm
        // mesmo com o cubo apoiado na mesa (logs de 10-23 a 11-03) e a
        // "correcao" nao muda o erro — quase toda soltura caia em re-pega, e
        // re-pegar em cima da pilha a derrubava. false = so' olha e registra
        // (memoria com o xy visto e o z esperado); true = re-pega e corrige.
        stack_verify_correct_ =
            this->declare_parameter<bool>("stack_verify_correct", false);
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
        // Auditoria 2026-08-07, item 2.4: verificacao de objeto preso por
        // esforco tambem no PLACE (garra fechando no vazio dentro do
        // container retornava sucesso fantasma). Limiares iniciais = os do
        // pick; CALIBRAR no robo real.
        verify_grasp_effort_ =
            this->declare_parameter<bool>("verify_grasp_effort", true);
        // 2026-08-31 (pedido do operador): a verificacao de esforco ao pegar
        // o cubo NO CONTAINER durante o place ("garra_vazia_no_container",
        // que ja reprovou pega valida com um dedo so) sai por default.
        // Religavel por parametro; a checagem da DEVOLUCAO (RETURN-CUBE)
        // continua sob verify_grasp_effort.
        verify_container_grasp_ =
            this->declare_parameter<bool>("place_verify_container_grasp", false);
        // 2026-08-31 (pedido do operador): EMPILHAR com a mesma pre-
        // aproximacao do pick — IK com o frame tcp2 (link5+0,30) como
        // ferramenta, re-deteccao da base dali, e so entao a descida.
        stack_pre_ik_tcp2_ = this->declare_parameter<bool>("place_pre_ik_tcp2", true);
        stack_pre_ik_tcp2_z_ = this->declare_parameter<double>("place_pre_ik_tcp2_z", 0.30);
        grasp_min_effort_nm_ =
            this->declare_parameter<double>("grasp_min_effort_nm", 0.15);
        grasp_min_effort_increase_nm_ =
            this->declare_parameter<double>(
                "grasp_min_effort_increase_nm", 0.05);
        grasp_effort_sample_duration_ =
            this->declare_parameter<double>(
                "grasp_effort_sample_duration", 0.4);   // 2026-11-26: 0,8 -> 0,4 s (vazia ~0,01, cheia ~0,85 Nm)
        grasp_effort_max_age_ =
            this->declare_parameter<double>("grasp_effort_max_age", 0.4);
        dynamic_joint_state_subscription_ =
            this->create_subscription<control_msgs::msg::DynamicJointState>(
                "/dynamic_joint_states",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &PlaceActionServer::onDynamicJointState,
                    this,
                    std::placeholders::_1));
        container_state_store_ =
            std::make_unique<manip_task_execution::ContainerStateStore>(container_state_file_);
        declarePlanningDefaults();

        tf_buffer_ =
            std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 2026-11-26 (operador: "retire todas as falas do robo [...] deixar ele o mais rapido possivel"):
        // sem voz por padrao (speech_enabled:=true volta).
        speech_enabled_ = this->declare_parameter<bool>("speech_enabled", false);
        speech_publisher_ =
            this->create_publisher<std_msgs::msg::String>("/manip/speech", 10);

        // Item 3.10 (gate da percepcao): espelho do /manip/pick_active — o
        // gate liga a camera enquanto qualquer um dos dois estiver ativo.
        place_active_publisher_ =
            this->create_publisher<std_msgs::msg::Bool>(
                "/manip/place_active",
                rclcpp::QoS(1).transient_local().reliable());
        task_label_publisher_ =
            this->create_publisher<std_msgs::msg::String>(
                "/manip/task_label", rclcpp::QoS(1).transient_local().reliable());
        publishPlaceActive(false);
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
        this->declare_parameter<std::vector<std::string>>(
            "slot_excluded_poses", std::vector<std::string>{});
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
        this->declare_parameter<double>("slot_margin_cap_m", 0.20);
        this->declare_parameter<double>("slot_tie_epsilon_m", 0.01);
        // Chegada no slot nomeado: o controlador aceita 0.30 rad por junta e
        // o creep sob carga (~0.13 rad em j3) vale ~2,6 cm — 4 cm separa
        // "chegou" de "parou longe" sem reprovar toda entrega.
        this->declare_parameter<double>("slot_named_pose_error_m", 0.04);
        this->declare_parameter<double>("max_pose_error_m", 0.025);
        this->declare_parameter<bool>("slot_memory_enabled", true);
        // TTL da memoria de slots (2026-10-19): 9 s era paliativo para a tag
        // duplicada (memoria + camera do MESMO bloco). Agora a memoria e'
        // deduplicada contra a camera e invalidada no pick/place
        // (removeTableSlotsForTag); o TTL so' protege contra registro orfao.
        this->declare_parameter<double>("slot_memory_ttl_sec", 600.0);
        this->declare_parameter<bool>("slot_fallback_free_xy_enabled", false);
        this->declare_parameter<double>("slot_fallback_grid_step_m", 0.02);
        this->declare_parameter<double>("slot_fallback_wrist_offset_rad", 0.0);
        this->declare_parameter<bool>("slot_observe_empty_gripper_first", false);
        // Abaixo desta margem os corpos se sobrepoem (cubo sobre cubo);
        // -1.0 = nunca recusar (decisao do operador: "coloca no menos ruim").
        // Para nunca empilhar: -0.025.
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
        // Deteccao de parede pelo /scan (linha de pontos ao lado da mesa).
        // OPT-IN ate ser validado na arena: so' ACRESCENTA paredes.
        this->declare_parameter<bool>("surface_wall_lidar_enabled", false);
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
        // Sem plano (mesa nao vista / sem espaco / no fora do ar): poses fixas.
        this->declare_parameter<bool>("surface_fallback_legacy_slots", true);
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
            "[SUPERFICIE] surface_place_enabled=%s (grade em %s; poses %zu; parede LiDAR %s)",
            surface_place_enabled_ ? "true" : "false", surface_grid_topic_.c_str(),
            surface_observe_poses_.size(), surface_wall_lidar_enabled_ ? "on" : "off");

        camera_info_topic_ = this->declare_parameter<std::string>(
            "camera_info_topic", "/camera/camera/color/camera_info");
        perception_warmup_timeout_ = this->declare_parameter<double>(
            "perception_warmup_timeout", 6.0);
        camera_info_subscription_ =
            this->create_subscription<sensor_msgs::msg::CameraInfo>(
                camera_info_topic_,
                rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr) {
                    camera_info_count_.fetch_add(1, std::memory_order_relaxed);
                    camera_info_last_ns_.store(
                        std::chrono::steady_clock::now()
                            .time_since_epoch().count(),
                        std::memory_order_relaxed);
                });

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

private:
    static std::string getDefaultContainerStatePath()
    {
        const char * home = std::getenv("HOME");
        if (home != nullptr && home[0] != '\0') {
            return std::string(home) + "/.config/caramelo/container_states.yaml";
        }
        return "container_states.yaml";
    }

    rclcpp_action::Server<PlaceTag>::SharedPtr
        action_server_;
    std::string container_state_file_;
    std::unique_ptr<manip_task_execution::ContainerStateStore> container_state_store_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr speech_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr place_active_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr task_label_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        camera_info_subscription_;
    std::atomic<std::uint64_t> camera_info_count_{0};
    std::atomic<std::int64_t> camera_info_last_ns_{0};
    std::vector<std::string> shelf_table_poses_;
    std::string ik_reference_frame_;

    // ---- Multi-place (2026-08-21): parametros relidos a cada goal ----
    bool slot_selection_enabled_{true};
    std::vector<std::string> slot_table_poses_;
    std::vector<std::string> slot_selection_ws_prefixes_;
    std::vector<std::string> slot_excluded_poses_;
    std::vector<std::string> slot_obstacle_tag_frames_;
    double slot_observe_dwell_sec_{0.5};
    double slot_observe_max_dz_m_{0.15};
    double slot_observe_min_radial_m_{0.10};
    double slot_min_clearance_m_{0.07};
    double slot_container_clearance_m_{0.13};
    double slot_margin_cap_m_{0.20};
    double slot_tie_epsilon_m_{0.01};
    double slot_named_pose_error_m_{0.04};
    double max_pose_error_m_{0.025};
    bool slot_memory_enabled_{true};
    double slot_memory_ttl_sec_{600.0};  ///< ver declare_parameter (19/10)
    bool slot_fallback_free_xy_enabled_{false};
    double slot_fallback_grid_step_m_{0.02};
    double slot_fallback_wrist_offset_rad_{0.0};
    bool slot_observe_empty_gripper_first_{false};
    double slot_overlap_refuse_margin_m_{-1.0};

    /// Obstaculo na mesa (tag vista agora ou slot usado antes), no frame da
    /// base do braco.
    struct TableObstacle
    {
        std::string frame;
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        double clearance{0.07};
        std::string origin;   ///< "tf" | "memoria"
        double age_sec{0.0};
        rclcpp::Time stamp;
    };

    /// Pose nomeada candidata (MesaX / MesaX.N) com a FK do TCP.
    struct TableSlotCandidate
    {
        std::string name;
        std::array<double, 5> q{};
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        bool is_center{false};
        double margin{0.0};
    };

    /// Onde o bloco foi (ou vai ser) solto — alimenta a memoria de slots.
    struct SlotDecision
    {
        std::string slot;          ///< pose nomeada, "free_xy", "stack:<base>" ou "slot:<tag>"
        std::string table_pose;    ///< nome-base da mesa
        Eigen::Vector3d p{0.0, 0.0, 0.0};
        double margin{0.0};
        /// 2026-10-21: posicao do CUBO (tag, face de cima) vista pela camera
        /// apos soltar, ou o topo esperado - vale sobre a FK do TCP na
        /// memoria (pilha: z do topo para o proximo nivel).
        std::optional<Eigen::Vector3d> cube_p;
    };

    // Estado por goal (zerado em execute()).
    std::optional<rclcpp::Time> pegar_obj_arrival_time_;
    std::map<std::string, TableObstacle> early_obstacles_;
    std::optional<SlotDecision> last_slot_decision_;

    // Empilhamento (2026-08-24), ver placeStackedOnFrame.
    double stack_place_z_offset_{0.05};
    double stack_place_x_offset_m_{0.0};
    double stack_place_y_offset_m_{0.0};
    double stack_pre_lift_m_{0.05};
    bool stack_fallback_to_table_{true};
    double stack_arrival_tolerance_m_{0.03};
    std::vector<double> stack_tilt_ladder_deg_;
    int stack_tag_samples_{5};
    int stack_tag_dwell_ms_{700};
    double stack_tag_max_spread_m_{0.02};
    int stack_settle_ms_{300};
    // Base da pilha lida de garra vazia antes do container (2026-11-03).
    bool stack_observe_before_pick_{true};
    bool stack_pre_observe_tcp2_{true};
    struct PreseenStackBase
    {
        std::string frame;
        geometry_msgs::msg::TransformStamped tf;  ///< em ik_reference_frame_
    };
    std::optional<PreseenStackBase> stack_preseen_base_;
    /// Juntas da pre-pose acima da pilha do ciclo atual (subida apos soltar).
    std::optional<std::array<double, 5>> stack_lift_q_;

    // ---- Pilha sobre a tag de referencia (2026-10-21), ver
    // verifyAndCorrectStackedCube. Defaults = os do declare_parameter.
    std::vector<int64_t> stack_reference_tag_ids_;
    // ---- Mesa de precisao refeita (2026-11-16), ver placeOnPpSlot.
    std::vector<int64_t> pp_slot_tag_ids_;
    double pp_tag_ate_o_furo_m_{0.046};
    std::vector<double> pp_recuo_m_{0.060, 0.025, 0.0};
    std::vector<double> pp_altura_m_{0.060, 0.040, 0.020};
    double pp_tolerancia_m_{0.001};
    int pp_correcoes_max_{2};
    double pp_entra_no_furo_m_{0.005};
    double pp_alinhar_base_m_{0.08};
    std::mutex execute_scope_mutex_;   ///< ver execute()
    /// Bloco visto DENTRO do slot na olhada de garra vazia (frame do slot): nao solta ali.
    std::string pp_slot_ocupado_;
    /// Soltou num slot da PP neste ciclo: o que o ajuste depois de soltar precisa.
    struct PpAjuste
    {
        std::string slot_frame;
        std::array<double, 5> q_olhar{};  ///< 1a parada alcancada: a camera ve o furo inteiro
        double z_soltura{0.0};            ///< z do TCP comandado na soltura
        Eigen::Vector3d tag_p{0.0, 0.0, 0.0};  ///< tag do slot lida antes de soltar
        Eigen::Vector3d fora{1.0, 0.0, 0.0};   ///< robo -> tag do slot, no tampo
    };
    std::optional<PpAjuste> pp_ajuste_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pp_medir_client_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pp_slot_pub_;
    /// Teto da correcao xy ao re-soltar um cubo da pilha (stack_verify_correct).
    static constexpr double kPileCorrectionMaxM = 0.02;
    double ref_drop_clearance_m_{0.005};
    bool stack_verify_after_release_{true};
    bool stack_verify_correct_{false};
    double stack_verify_xy_tolerance_m_{0.012};
    double stack_verify_z_tolerance_m_{0.012};
    bool stack_align_yaw_{true};
    bool stack_memory_fallback_{true};
    int stack_max_level_{4};
    int precision_verify_timeout_ms_{2500};
    /// A correcao da pilha (stack_verify_correct) re-soltou o cubo e ele ficou
    /// na mesa sem confirmacao: se o goal falhar, o container de bordo e'
    /// marcado vazio.
    bool cube_left_on_table_{false};
    /// Verificacao pendente apos soltar na pilha/referencia (runPlaceCycle).
    struct PostReleaseCheck
    {
        std::string base_frame;
        manip_task_execution::StackTargetKind kind{manip_task_execution::StackTargetKind::kCube};
        Eigen::Vector3d expected_top{0.0, 0.0, 0.0};  ///< onde a tag do cubo solto deve ficar
        double yaw{0.0};                               ///< yaw da base (linha dos dedos)
        Eigen::Vector3d tcp_target{0.0, 0.0, 0.0};    ///< TCP mandado na soltura
        double fk_err_xy_m{-1.0};                      ///< erro XY por FK na soltura
    };
    std::optional<PostReleaseCheck> post_release_check_;

    // Container por cor na mesa (2026-08-25), ver placeIntoContainer.
    std::string container_frame_red_;
    std::string container_frame_blue_;
    double container_rim_height_m_{0.07};
    double container_drop_clearance_m_{0.03};
    double cube_height_m_{0.042};
    double container_detect_timeout_sec_{3.0};
    double container_arrival_tolerance_m_{0.03};   // erro em XY (o que decide se cai dentro)
    double container_arrival_z_tolerance_m_{0.06}; // erro em Z: o braco estendido afunda ~2,5 cm (medido 25/08)
    std::vector<double> container_tilt_ladder_deg_;
    bool container_fallback_to_table_{true};
    std::string container_plane_topic_;
    bool container_search_lateral_{true};
    bool container_observe_before_pick_{true};
    /// Container visto de garra vazia (preObserve) — reusado sem reler com o bloco.
    std::optional<PreseenStackBase> container_preseen_;
    double container_search_timeout_sec_{1.5};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr container_plane_z_pub_;
    /// Cota da borda publicada para o goal atual (autoridade do Z do drop).
    std::optional<double> container_plane_z_;
    /// O braco saiu de pegar_obj durante placeIntoContainer (fallback recolhe).
    bool container_arm_moved_{false};
    bool container_exit_pending_{false};   // soltou no container: fechar garra, subir j2/j3, depois o resto
    bool container_close_gripper_on_exit_{true};
    // Varios blocos no mesmo container: candidatos de deslocamento do ponto
    // de soltura no eixo LONGO/curto do container (m). O escolhido e' o mais
    // longe dos blocos ja soltos la (memoria de slots).
    std::vector<double> container_slot_offsets_long_m_{0.022, -0.022, 0.0};
    std::vector<double> container_slot_offsets_short_m_{0.0, 0.0, 0.0};
    double container_exit_gripper_position_{0.170};  // manip_joint6/7: fechada 0.170, aberta -0.2265

    // ---- Fila de alcance (2026-08-28) ----
    bool unreachable_bailout_enabled_{true};
    std::vector<double> unreachable_shift_candidates_m_{0.10, 0.15, 0.20, 0.25};
    double unreachable_shift_margin_m_{0.02};
    // Estado POR GOAL (zerado em execute()): o container/pilha foi VISTO e
    // nenhum candidato x inclinacao teve IK antes de qualquer movimento.
    bool last_failure_unreachable_{false};
    // Sugestao de deslocamento da base (base_footprint, + = esquerda; 0 =
    // de lado nao resolve), so calculada no caminho de saida cedo.
    double last_suggested_shift_m_{0.0};
    // Alvos 3D (manip_base_link) que a escada nao alcancou, na ordem de
    // preferencia (container: candidatos de slot; pilha: 1 alvo). O 1o vira
    // target_x/target_y do result e decide a direcao da busca.
    std::vector<Eigen::Vector3d> last_unreachable_targets_;
    /// O braco saiu de pegar_obj durante placeStackedOnFrame (pre-alinhamento
    /// lateral) — a devolucao do cubo passa por pegar_obj antes.
    bool stack_arm_moved_{false};

    // ---- Superficie livre (2026-10-19), ver placeWithSurfacePlanner ----
    bool surface_place_enabled_{true};
    std::vector<std::string> surface_observe_poses_;
    bool surface_observe_lazy_{true};
    int surface_observe_settle_ms_{300};
    double surface_observe_timeout_sec_{5.0};
    int surface_min_frames_{2};
    std::string surface_grid_topic_;
    std::string surface_observe_topic_;
    std::string surface_table_plane_topic_;
    double surface_cube_size_m_{0.041};
    double surface_footprint_radius_m_{0.029};
    double surface_edge_clearance_m_{0.02};
    double surface_object_clearance_m_{0.02};
    double surface_wall_clearance_m_{0.10};
    double surface_zone_depth_m_{0.20};
    double surface_safety_margin_m_{0.005};
    bool surface_front_fallback_enabled_{true};
    double surface_front_fallback_y_m_{0.163};
    std::string surface_wall_sides_default_;
    bool surface_front_lidar_enabled_{true};
    double surface_front_lidar_half_width_m_{0.25};
    double surface_front_lidar_max_dev_m_{0.12};
    double surface_front_prior_tolerance_m_{0.06};
    bool surface_wall_lidar_enabled_{false};
    std::string surface_scan_topic_;
    std::vector<double> surface_tilt_ladder_deg_{15.0, 30.0};
    double surface_pre_lift_m_{0.05};
    double surface_drop_clearance_m_{0.0};
    double surface_arrival_xy_tolerance_m_{0.02};
    double surface_arrival_z_tolerance_m_{0.06};
    int surface_max_ik_candidates_{12};
    double surface_candidate_spacing_m_{0.02};
    double surface_max_reach_radius_m_{0.45};
    double surface_weight_obstacle_{1.0};
    double surface_weight_edge_{0.5};
    double surface_weight_preferred_{0.6};
    double surface_clearance_cap_m_{0.06};
    double surface_desired_object_clearance_m_{0.06};
    double surface_weight_below_desired_{5.0};
    bool surface_fallback_legacy_slots_{true};
    std::string surface_front_prior_mode_{"camera_first"};
    std::string surface_grid_color_topic_;
    bool surface_replan_color_enabled_{true};
    int surface_island_max_cells_{150};
    /// Motivo estruturado da ultima passagem pela superficie (vai para
    /// result.message): "sem_espaco: validas 0 (rejeitadas: ...)", etc.
    std::string last_surface_summary_;
    /// O braco saiu de pegar_obj para observar (tag_direita/esquerda).
    bool surface_arm_moved_{false};
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr surface_grid_subscription_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr surface_grid_color_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr surface_observe_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr table_plane_z_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr table_height_sub_;
    /// Tampo acima do chao medido no docking (NaN = sem medida deste docking).
    std::atomic<double> measured_table_h_{std::numeric_limits<double>::quiet_NaN()};
    std::mutex surface_mutex_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_surface_grid_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_surface_grid_color_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
    std::uint64_t surface_grid_count_{0};
    /// Deslocamento lateral acumulado da base (m, + = esquerda), do
    /// /manip/base_shift_total (dock_align_node). 0 sem publicacao.
    std::atomic<double> base_shift_total_{0.0};
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr base_shift_total_subscription_;

    std::string camera_info_topic_;
    double perception_warmup_timeout_{6.0};
    double container_place_z_offset_;
    std::unique_ptr<manip_task_execution::ManipulatorExecutionLock> execution_lock_;
    bool speech_enabled_{false};
    bool skip_missing_place_tag_{true};
    bool verify_grasp_effort_{true};
    bool verify_container_grasp_{false};
    bool stack_pre_ik_tcp2_{true};
    double stack_pre_ik_tcp2_z_{0.30};
    double grasp_min_effort_nm_{0.15};
    double grasp_min_effort_increase_nm_{0.05};
    double grasp_effort_sample_duration_{0.8};
    double grasp_effort_max_age_{0.4};
    rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr
        dynamic_joint_state_subscription_;
    std::mutex effort_mutex_;
    double motor6_effort_{0.0};
    double motor7_effort_{0.0};
    std::chrono::steady_clock::time_point effort_update_time_;
    std::uint64_t effort_update_sequence_{0};
    bool effort_available_{false};
    // Item 2.5: causa da ultima falha (vira fail_reason no result).
    std::string last_place_failure_reason_;
    std::atomic_bool cancel_requested_{false};
    std::mutex active_interfaces_mutex_;
    std::shared_ptr<MoveGroupInterface> active_arm_;
    std::shared_ptr<MoveGroupInterface> active_gripper_;

    class ExecutionGuard
    {
    public:
        explicit ExecutionGuard(PlaceActionServer & server)
        : server_(server)
        {
        }

        ~ExecutionGuard()
        {
            release();
        }

        // Libera os recursos UMA unica vez por goal (verificacao adversarial
        // 2026-08-10): a 2a chamada soltava o flock ja readquirido pelo goal
        // seguinte (a flag do lock e compartilhada entre goals e entre os
        // nos pick/place).
        void release()
        {
            if (!released_) {
                released_ = true;
                server_.releaseExecutionResources();
            }
        }

    private:
        PlaceActionServer & server_;
        bool released_{false};
    };

    bool cancellationRequested() const
    {
        return cancel_requested_.load();
    }

    static std::string spokenTargetName(std::string target)
    {
        constexpr char tag_prefix[] = "tag_";
        if (target.rfind(tag_prefix, 0) == 0) {
            target.erase(0, sizeof(tag_prefix) - 1);
            target = "tag " + target;
        } else if (target.rfind("ct_", 0) == 0 && target.size() > 3) {
            target = "container " + target.substr(3);   // ct_vermelho -> container vermelho
        } else if (target.rfind("ct", 0) == 0 && target.size() > 2) {
            target = "container " + target.substr(2);
        }
        for (char & character : target) {
            if (character == '_') {
                character = ' ';
            }
        }
        return target;
    }

    void speak(const std::string & text)
    {
        if (!speech_enabled_ || text.empty()) {
            return;
        }

        std_msgs::msg::String message;
        message.data = text;
        speech_publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), "[SPEECH] %s", text.c_str());
    }

    void setActiveInterfaces(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper)
    {
        std::lock_guard<std::mutex> lock(active_interfaces_mutex_);
        active_arm_ = arm;
        active_gripper_ = gripper;
    }

    void releaseExecutionResources()
    {
        publishPlaceActive(false);
        publishTaskLabel("");
        publishSurfaceObserve(false);
        // AUDITORIA 31/08 (espelho do pick, item 2.6): NAO zerar os MGIs —
        // manter um vivo preserva o CurrentStateMonitor aquecido e evita, a
        // CADA goal, re-parse do URDF (MBs) + ~10 endpoints DDS criados e
        // destruidos que TODOS os peers (Pi incluida) precisam rastrear.
        cancel_requested_.store(false);
        execution_lock_->release();
    }


    // 2026-11-25 (pedido do operador): rotulo do que o braco esta fazendo,
    // para o task_viewer (janela em tela cheia durante o pick/place). Vazio
    // = terminou (a janela fecha). Latched: quem sobe depois ve o atual.
    void publishTaskLabel(const std::string & text)
    {
        std_msgs::msg::String message;
        message.data = text;
        task_label_publisher_->publish(message);
    }

    static std::string tagLabelName(const std::string & tag_frame)
    {
        return tag_frame.rfind("tag_", 0) == 0 ? "TAG " + tag_frame.substr(4) : tag_frame;
    }

    void publishPlaceActive(bool active)
    {
        std_msgs::msg::Bool message;
        message.data = active;
        place_active_publisher_->publish(message);
    }

    // Item 3.10: gemeo do waitForCameraStream do pick — ver comentario la.
    void waitForCameraStream(const std::string & cycle_name)
    {
        if (perception_warmup_timeout_ <= 0.0 ||
            this->count_publishers(camera_info_topic_) == 0)
        {
            return;
        }

        const auto now_ns =
            std::chrono::steady_clock::now().time_since_epoch().count();
        const auto last_ns = camera_info_last_ns_.load(std::memory_order_relaxed);
        constexpr std::int64_t kFreshNs = 500'000'000;  // 0,5 s
        if (last_ns != 0 && (now_ns - last_ns) < kFreshNs) {
            return;
        }

        const auto baseline = camera_info_count_.load(std::memory_order_relaxed);
        const auto start = std::chrono::steady_clock::now();
        const auto deadline =
            start + std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(perception_warmup_timeout_));

        while (std::chrono::steady_clock::now() < deadline) {
            if (cancellationRequested()) {
                return;
            }
            if (camera_info_count_.load(std::memory_order_relaxed) >= baseline + 2) {
                RCLCPP_INFO(
                    get_logger(),
                    "[%s] camera voltou a streamar em %.1fs",
                    cycle_name.c_str(),
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - start).count());
                return;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(50));
        }

        RCLCPP_WARN(
            get_logger(),
            "[%s] camera nao entregou frame em %.1fs (%s) — seguindo assim mesmo.",
            cycle_name.c_str(),
            perception_warmup_timeout_,
            camera_info_topic_.c_str());
    }

    void stopActiveMotion()
    {
        std::shared_ptr<MoveGroupInterface> arm;
        std::shared_ptr<MoveGroupInterface> gripper;
        std::shared_ptr<MoveGroupInterface> combo;
        {
            std::lock_guard<std::mutex> lock(active_interfaces_mutex_);
            arm = active_arm_;
            gripper = active_gripper_;
            combo = active_combo_;
        }
        if (arm) {
            arm->stop();
        }
        if (gripper) {
            gripper->stop();
        }
        if (combo) {
            combo->stop();   // 2026-11-26: trajetoria braco+garra (arm_with_gripper)
        }
    }

    bool sleepInterruptibly(const std::chrono::milliseconds duration)
    {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            if (cancellationRequested()) {
                return false;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(50));
        }
        return true;
    }

    void declarePlanningDefaults()
    {
        if (!this->has_parameter("ompl.planning_plugins")) {
            this->declare_parameter<std::vector<std::string>>(
                "ompl.planning_plugins",
                std::vector<std::string>{"ompl_interface/OMPLPlanner"});
        }
        if (!this->has_parameter("ompl.planning_plugin")) {
            this->declare_parameter<std::string>(
                "ompl.planning_plugin",
                "ompl_interface/OMPLPlanner");
        }
        if (!this->has_parameter("ompl.request_adapters")) {
            this->declare_parameter<std::vector<std::string>>(
                "ompl.request_adapters",
                std::vector<std::string>{
                    "default_planning_request_adapters/ResolveConstraintFrames",
                    "default_planning_request_adapters/ValidateWorkspaceBounds",
                    "default_planning_request_adapters/CheckStartStateBounds",
                    "default_planning_request_adapters/CheckStartStateCollision"});
        }
        if (!this->has_parameter("ompl.response_adapters")) {
            this->declare_parameter<std::vector<std::string>>(
                "ompl.response_adapters",
                std::vector<std::string>{
                    "default_planning_response_adapters/ValidateSolution",
                    "default_planning_response_adapters/DisplayMotionPath"});
        }
        if (!this->has_parameter("ompl.start_state_max_bounds_error")) {
            this->declare_parameter<double>("ompl.start_state_max_bounds_error", 0.1);
        }

        if (!this->has_parameter("robot_description_kinematics.arm.kinematics_solver")) {
            this->declare_parameter<std::string>(
                "robot_description_kinematics.arm.kinematics_solver",
                "pick_ik/PickIkPlugin");
        }
        if (!this->has_parameter("robot_description_kinematics.arm.kinematics_solver_timeout")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.kinematics_solver_timeout",
                0.2);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.mode")) {
            this->declare_parameter<std::string>(
                "robot_description_kinematics.arm.mode",
                "global");
        }
        if (!this->has_parameter("robot_description_kinematics.arm.position_scale")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.position_scale",
                1.0);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.rotation_scale")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.rotation_scale",
                0.03);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.position_threshold")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.position_threshold",
                0.001);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.orientation_threshold")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.orientation_threshold",
                0.08);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.cost_threshold")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.cost_threshold",
                0.001);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.minimal_displacement_weight")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.minimal_displacement_weight",
                0.02);
        }
        if (!this->has_parameter("robot_description_kinematics.arm.gd_step_size")) {
            this->declare_parameter<double>(
                "robot_description_kinematics.arm.gd_step_size",
                0.0008);
        }

        if (!this->has_parameter("arm.kinematics_solver")) {
            this->declare_parameter<std::string>("arm.kinematics_solver", "pick_ik/PickIkPlugin");
        }
        if (!this->has_parameter("arm.kinematics_solver_timeout")) {
            this->declare_parameter<double>("arm.kinematics_solver_timeout", 0.2);
        }
        if (!this->has_parameter("arm.mode")) {
            this->declare_parameter<std::string>("arm.mode", "global");
        }
        if (!this->has_parameter("arm.position_scale")) {
            this->declare_parameter<double>("arm.position_scale", 1.0);
        }
        if (!this->has_parameter("arm.rotation_scale")) {
            this->declare_parameter<double>("arm.rotation_scale", 0.03);
        }
        if (!this->has_parameter("arm.position_threshold")) {
            this->declare_parameter<double>("arm.position_threshold", 0.001);
        }
        if (!this->has_parameter("arm.orientation_threshold")) {
            this->declare_parameter<double>("arm.orientation_threshold", 0.30);
        }
        if (!this->has_parameter("arm.cost_threshold")) {
            this->declare_parameter<double>("arm.cost_threshold", 0.001);
        }
        if (!this->has_parameter("arm.minimal_displacement_weight")) {
            this->declare_parameter<double>("arm.minimal_displacement_weight", 0.02);
        }
        if (!this->has_parameter("arm.gd_step_size")) {
            this->declare_parameter<double>("arm.gd_step_size", 0.0008);
        }

        std::vector<std::string> planning_plugins;
        if (!this->get_parameter("ompl.planning_plugins", planning_plugins) ||
            planning_plugins.empty() || planning_plugins.front().empty()) {
            this->set_parameter(
                rclcpp::Parameter(
                    "ompl.planning_plugins",
                    std::vector<std::string>{"ompl_interface/OMPLPlanner"}));
        }

        std::string planning_plugin;
        if (!this->get_parameter("ompl.planning_plugin", planning_plugin) ||
            planning_plugin.empty()) {
            this->set_parameter(
                rclcpp::Parameter("ompl.planning_plugin", "ompl_interface/OMPLPlanner"));
        }

        std::string kinematics_solver;
        if (!this->get_parameter(
                "robot_description_kinematics.arm.kinematics_solver",
                kinematics_solver) ||
            kinematics_solver.empty()) {
            this->set_parameter(
                rclcpp::Parameter(
                    "robot_description_kinematics.arm.kinematics_solver",
                    "pick_ik/PickIkPlugin"));
        }

        if (!this->get_parameter("arm.kinematics_solver", kinematics_solver) ||
            kinematics_solver.empty()) {
            this->set_parameter(
                rclcpp::Parameter("arm.kinematics_solver", "pick_ik/PickIkPlugin"));
        }
    }

    void publishStage(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage)
    {
        auto feedback = std::make_shared<PlaceTag::Feedback>();
        feedback->current_stage = stage;
        goal_handle->publish_feedback(feedback);
        RCLCPP_INFO(get_logger(), "[PLACE] stage=%s", stage.c_str());
    }

    // Auditoria 2026-08-07, item 1.2: sem prazo, o construtor do
    // MoveGroupInterface espera o action server do move_group PARA SEMPRE.
    // 15s folgados; no estouro devolve nullptr e o chamador falha o goal.
    std::shared_ptr<MoveGroupInterface> makeInterfaceWithTimeout(
        const std::string & group)
    {
        // Sonda ANTES de construir (teste mock 2026-08-07): sem move_group no
        // ar, o construtor do MGI aborta o processo inteiro (SIGABRT em thread
        // interna do MoveIt, fora do alcance do try/catch).
        auto probe = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(
            shared_from_this(), "move_action");
        if (!probe->wait_for_action_server(std::chrono::seconds(15))) {
            RCLCPP_ERROR_STREAM(
                get_logger(),
                "move_group ('/move_action') indisponivel em 15s — nao "
                "construindo MoveGroupInterface('" << group << "').");
            return nullptr;
        }
        try {
            return std::make_shared<MoveGroupInterface>(
                shared_from_this(), group,
                std::shared_ptr<tf2_ros::Buffer>(),
                rclcpp::Duration::from_seconds(15.0));
        } catch (const std::exception & e) {
            RCLCPP_ERROR_STREAM(
                get_logger(),
                "MoveGroupInterface('" << group << "') indisponivel em 15s: "
                    << e.what());
            return nullptr;
        }
    }

    // 2026-11-26 (operador: "fazer a abertura da garra conforme o resto do
    // manipulador se mexe"): braco + garra numa trajetoria so' (grupo
    // arm_with_gripper do caramelo.srdf, estados = poses do braco + garra
    // aberta). A interface e' criada UMA vez (criar MGI por goal ja' travou,
    // 17/11). false = nao deu (sem o grupo/estado no move_group, plano ou
    // execucao falhou): quem chama faz o caminho antigo (abre, depois move).
    bool moveArmWithGripper(const std::string & pose, const std::string & label)
    {
        if (!this->get_parameter("usar_arm_with_gripper").as_bool()) {
            return false;
        }
        if (!combo_iface_ && !combo_tried_) {
            combo_tried_ = true;
            combo_iface_ = makeInterfaceWithTimeout("arm_with_gripper");
            if (!combo_iface_) {
                RCLCPP_WARN(
                    get_logger(),
                    "[BRACO+GARRA] grupo 'arm_with_gripper' indisponivel (move_group com a SRDF antiga?) "
                    "- abro a garra e depois movo, como antes.");
            }
        }
        if (!combo_iface_ || cancellationRequested()) {
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(active_interfaces_mutex_);
            active_combo_ = combo_iface_;
        }
        combo_iface_->clearPoseTargets();
        combo_iface_->setStartStateToCurrentState();
        combo_iface_->setMaxVelocityScalingFactor(1.0);
        combo_iface_->setMaxAccelerationScalingFactor(1.0);
        if (!combo_iface_->setNamedTarget(pose)) {
            RCLCPP_WARN(
                get_logger(), "[BRACO+GARRA] sem o estado '%s' em arm_with_gripper - caminho antigo.",
                pose.c_str());
            return false;
        }
        if (!planAndExecute(combo_iface_, label + " [braco+garra]")) {
            RCLCPP_WARN(get_logger(), "[BRACO+GARRA] '%s' falhou - caminho antigo.", pose.c_str());
            return false;
        }
        return true;
    }

    // 2026-11-17: pick e place criavam DUAS MoveGroupInterface novas a cada goal
    // (as do goal anterior ficavam vivas ate' a troca) e essa criacao travou
    // para sempre 2 vezes no robo, sempre na do gripper logo depois do "Ready
    // ... group arm" (15:48:32 e 17:19:44; juntas, laser e move_group vivos;
    // a 2a com 1 s de respiro entre os pedidos, entao nao era pedido colado).
    // Sem a pilha do processo nao sei em que chamada. Agora as interfaces sao
    // criadas no 1o goal e reaproveitadas: nada que elas guardam entre goals
    // faz falta (alvos e start state zerados aqui; frame, prazos e escalas
    // sao reaplicados no inicio de cada goal; a ferramenta e' sempre pedida
    // antes de usar).
    std::shared_ptr<MoveGroupInterface> interfaceFor(const std::string & group)
    {
        std::shared_ptr<MoveGroupInterface> mgi;
        {
            std::lock_guard<std::mutex> lock(active_interfaces_mutex_);
            mgi = group == "arm" ? active_arm_ : active_gripper_;
        }
        if (!mgi) {
            return makeInterfaceWithTimeout(group);
        }
        mgi->clearPoseTargets();
        mgi->setStartStateToCurrentState();
        return mgi;
    }

    // ---- Deadlines client-side (auditoria 2026-08-07, item 1.1) ----
    // Espelho exato dos wrappers do pick: plan/execute do MoveGroupInterface
    // bloqueiam SEM timeout; resposta perdida no DDS = espera infinita (e no
    // place a thread pendurada segura o flock do braco, matando pick E place).
    // Prazos largos: plan 25s; execute = duracao planejada x3 + 3s + 10s.
    template<typename Fn>
    bool runWithDeadline(Fn && fn, double timeout_s, const std::string & label)
    {
        auto prom = std::make_shared<std::promise<bool>>();
        auto fut = prom->get_future();
        std::thread(
            [prom, fn = std::forward<Fn>(fn)]() mutable {
                bool ok = false;
                try {
                    ok = fn();
                } catch (...) {
                }
                try {
                    prom->set_value(ok);
                } catch (...) {
                }
            }).detach();
        if (fut.wait_for(std::chrono::duration<double>(timeout_s)) ==
            std::future_status::ready)
        {
            return fut.get();
        }
        RCLCPP_FATAL_STREAM(
            get_logger(),
            "DEADLINE de " << timeout_s << "s estourado em '" << label
                << "'. Olhe o log do move_group ANTES de culpar a rede: "
                   "(a) 'Controller is taking too long to execute trajectory' "
                   "= o braco pode ter CHEGADO e o joint_trajectory_controller "
                   "nao declarou sucesso (tolerancia/goal_time do controlador "
                   "na Pi) — acao saudavel cortada, ajuste as constraints; "
                   "(b) silencio no move_group = chamada realmente pendurada "
                   "(perda DDS), e estouros repetidos pedem reiniciar o no.");
        return false;
    }

    static double plannedTrajectoryDurationSec(const MoveGroupInterface::Plan & plan)
    {
        const auto & pts = plan.trajectory.joint_trajectory.points;
        if (pts.empty()) {
            return 0.0;
        }
        return rclcpp::Duration(pts.back().time_from_start).seconds();
    }

    bool planWithDeadline(
        const std::shared_ptr<MoveGroupInterface> & iface,
        MoveGroupInterface::Plan & plan_out,
        const std::string & label)
    {
        auto plan_box = std::make_shared<MoveGroupInterface::Plan>();
        const bool ok = runWithDeadline(
            [iface, plan_box]() {
                return iface->plan(*plan_box) ==
                       moveit::core::MoveItErrorCode::SUCCESS;
            },
            25.0, label + " [plan]");
        if (ok) {
            plan_out = *plan_box;
        } else {
            iface->stop();
        }
        return ok;
    }

    bool executeWithDeadline(
        const std::shared_ptr<MoveGroupInterface> & iface,
        const MoveGroupInterface::Plan & plan,
        const std::string & label)
    {
        const double timeout_s =
            plannedTrajectoryDurationSec(plan) * 3.0 + 3.0 + 10.0;
        auto plan_box = std::make_shared<MoveGroupInterface::Plan>(plan);
        const bool ok = runWithDeadline(
            [iface, plan_box]() {
                return iface->execute(*plan_box) ==
                       moveit::core::MoveItErrorCode::SUCCESS;
            },
            timeout_s, label + " [execute]");
        if (!ok) {
            iface->stop();
        } else {
            // 2026-10-27: o JTC da Pi devolve SUCCEEDED com os servos ainda
            // convergindo (3,0 rad/s, goal 0,30 rad); planejar a proxima
            // trajetoria agora rende "start point deviates > 0.01" no
            // move_group. Espera o grupo PARAR (ver arm_settle.hpp).
            manip_task_execution::settleAfterMove(
                *iface, settle_params_, this->get_logger(), label,
                [this]() { return cancellationRequested(); }, joint_cache_.get());
        }
        return ok;
    }

    bool planAndExecute(
        const std::shared_ptr<MoveGroupInterface> & iface,
        const std::string & label)
    {
        if (cancellationRequested()) {
            return false;
        }

        MoveGroupInterface::Plan plan;

        if (!planWithDeadline(iface, plan, label)) {
            RCLCPP_ERROR_STREAM(get_logger(), "Planning failed: " << label);
            return false;
        }

        if (cancellationRequested()) {
            return false;
        }

        const bool exec_ok = executeWithDeadline(iface, plan, label);
        if (cancellationRequested()) {
            return false;
        }
        if (!exec_ok) {
            RCLCPP_ERROR_STREAM(get_logger(), "Execution failed: " << label);
            return false;
        }

        return true;
    }

    // 2026-11-26 (velocidade entre movimentos): estado do braco pela HORA DE
    // CHEGADA do joint_states (JointStateCache, arm_settle.hpp), sem esperar
    // uma amostra com carimbo mais novo que o relogio do PC (com o relogio da
    // Pi atrasado, cada getCurrentState(2.0) custava o atraso, ~0,43 s).
    // Amostra velha (> 0,1 s) => o metodo antigo do MoveGroupInterface.
    bool armStateAvailable(const std::shared_ptr<MoveGroupInterface> & arm)
    {
        std::vector<double> v;
        if (joint_cache_ && joint_cache_->read(arm->getJointNames(), 0.1, v)) {
            return true;
        }
        return static_cast<bool>(arm->getCurrentState(2.0));
    }

    std::vector<double> currentArmJoints(const std::shared_ptr<MoveGroupInterface> & arm)
    {
        std::vector<double> v;
        if (joint_cache_ && joint_cache_->read(arm->getJointNames(), 0.1, v)) {
            return v;
        }
        return arm->getCurrentJointValues();
    }

    /// Move o braco para um alvo em espaco de juntas (5 valores) planejando
    /// pelo MoveIt — mantem checagem de colisao, deadlines e retries.
    /// Espelho do moveToJointTarget validado no no de pick (2026-08-17).
    bool moveToJointTarget(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q,
        const std::string & label)
    {
        if (cancellationRequested()) {
            return false;
        }
        if (!armStateAvailable(arm)) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Sem estado atual do braco antes de '%s'.", label.c_str());
            return false;
        }

        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setJointValueTarget(std::vector<double>(q.begin(), q.end()));
        if (planAndExecute(arm, label)) {
            return true;
        }

        // Loga o erro por junta para o teste apontar o culpado na hora
        // (mesma telemetria do pick, 2026-08-13).
        const std::vector<double> atual = arm->getCurrentJointValues();
        for (std::size_t i = 0; i < q.size() && i < atual.size(); ++i) {
            const double erro = atual[i] - q[i];
            RCLCPP_ERROR(
                this->get_logger(),
                "[%s] j%zu alvo=%.4f atual=%.4f erro=%+.4f rad%s",
                label.c_str(), i + 1, q[i], atual[i], erro,
                std::abs(erro) > 0.10 ? "  <-- FORA da tolerancia 0.10" : "");
        }
        return false;
    }

    static bool isContainerTarget(const std::string & target)
    {
        if (target.size() <= 2 || target[0] != 'c' || target[1] != 't') {
            return false;
        }

        for (std::size_t i = 2; i < target.size(); ++i) {
            if (!std::isdigit(static_cast<unsigned char>(target[i]))) {
                return false;
            }
        }

        return true;
    }

    static bool isTagTarget(const std::string & target)
    {
        return target.rfind("tag_", 0) == 0;
    }

    static bool isTfPlaceTarget(const std::string & target)
    {
        return isContainerTarget(target) || isTagTarget(target);
    }

    /// Pose de mesa que fica numa prateleira (entrega com waypoint).
    bool isShelfPlaceTarget(const std::string & target) const
    {
        return std::find(
            shelf_table_poses_.begin(), shelf_table_poses_.end(),
            target) != shelf_table_poses_.end();
    }

    /// Waypoint obrigatorio da prateleira. Falhar aqui e falhar a entrega:
    /// seguir direto para a pose de mesa bate na estante.
    bool goToShelfWaypoint(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & label)
    {
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(kShelfWaypointPose);
        return planAndExecuteShelfSlow(arm, label);
    }

    /// planAndExecute com a velocidade reduzida da prateleira (2026-10-27);
    /// devolve os fatores a 1.0 (o resto do ciclo roda a 1.0).
    bool planAndExecuteShelfSlow(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & label)
    {
        const auto factor = [this](const char * name) {
                return std::clamp(this->get_parameter(name).as_double(), 0.05, 1.0);
            };
        const double vel = factor("shelf_velocity_scaling");
        const double acc = factor("shelf_acceleration_scaling");
        RCLCPP_INFO(
            get_logger(), "[SHELF] %s com velocidade %.2f / aceleracao %.2f.",
            label.c_str(), vel, acc);
        arm->setMaxVelocityScalingFactor(vel);
        arm->setMaxAccelerationScalingFactor(acc);
        const bool ok = planAndExecute(arm, label);
        arm->setMaxVelocityScalingFactor(1.0);
        arm->setMaxAccelerationScalingFactor(1.0);
        return ok;
    }

    static constexpr const char * kShelfWaypointPose = "pirocao";

    geometry_msgs::msg::TransformStamped getTagTransform(
        const std::string & reference_frame,
        const std::string & tag_frame) const
    {
        return tf_buffer_->lookupTransform(
            reference_frame,
            tag_frame,
            tf2::TimePointZero,
            tf2::durationFromSec(0.5));
    }

    bool waitForTagTransform(
        const std::string & reference_frame,
        const std::string & tag_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::chrono::milliseconds timeout,
        const std::chrono::milliseconds retry_period,
        const std::string & cycle_name)
    {
        const auto start = std::chrono::steady_clock::now();
        tf2::TransformException last_ex("unknown TF error");
        double stale_age_sec = -1.0;

        while (std::chrono::steady_clock::now() - start < timeout) {
            if (cancellationRequested()) {
                RCLCPP_WARN(
                    get_logger(),
                    "[%s] canceled while waiting for TF",
                    cycle_name.c_str());
                return false;
            }
            try {
                out_tf = getTagTransform(reference_frame, tag_frame);
                // Transform existir nao basta: precisa ser deteccao RECENTE.
                const double age_sec =
                    (this->get_clock()->now() - rclcpp::Time(out_tf.header.stamp)).seconds();
                // 2026-11-16 (run_20261116_180232): com o carimbo da camera
                // ADIANTADO (ate' 2,6 s) a idade fica negativa, passava aqui e
                // a tag era cruzada com a pose do braco de outro instante
                // (tag "5 cm mais baixa e girada 36 graus": o braco afundou na
                // mesa). Idade valida = de -0,15 s ate' o maximo.
                if (age_sec <= max_tag_age_sec_ && age_sec >= kMinTagAgeSec) {
                    return true;
                }
                stale_age_sec = age_sec;
            } catch (const tf2::TransformException & ex) {
                last_ex = ex;
            }

            if (!sleepInterruptibly(retry_period)) {
                return false;
            }
        }

        if (stale_age_sec >= 0.0) {
            RCLCPP_ERROR_STREAM(
                get_logger(),
                "[" << cycle_name << "] Tag " << tag_frame
                    << " vista pela ultima vez ha " << stale_age_sec
                    << " s (max " << max_tag_age_sec_
                    << " s) — a camera NAO esta vendo a tag agora"
                    << (stale_age_sec < 0.0 ?
                    " (idade NEGATIVA: o carimbo da camera esta' adiantado em relacao ao relogio)." :
                    "."));
        } else {
            RCLCPP_ERROR_STREAM(
                get_logger(),
                "[" << cycle_name << "] Timed out waiting TF "
                    << reference_frame << " <- " << tag_frame
                    << " after " << timeout.count() << " ms. Last error: "
                    << last_ex.what());
        }
        return false;
    }

    double max_tag_age_sec_{1.0};
    /// Carimbo no futuro alem disto = relogio da camera fora de sincronia: leitura recusada.
    static constexpr double kMinTagAgeSec = -0.15;
    manip_task_execution::ArmSettleParams settle_params_;
    std::unique_ptr<manip_task_execution::JointStateCache> joint_cache_;
    std::shared_ptr<MoveGroupInterface> combo_iface_;   ///< arm_with_gripper (criada 1x)
    std::shared_ptr<MoveGroupInterface> active_combo_;  ///< para o stop no cancelamento
    bool combo_tried_{false};

    /// Leitura da tag por MEDIANA de varias deteccoes (2026-09-14).
    ///
    /// POR QUE: o empilhamento derivava o alvo de UMA transform
    /// (waitForTagTransform devolve a primeira leitura com idade <=
    /// max_tag_age_sec_). Todo o ruido daquele quadro de AprilTag — que e'
    /// maior em z e no yaw do que em x/y — entrava direto na cota da pilha,
    /// sem nenhuma chance de ser filtrado depois: o passo seguinte ja e' a
    /// descida e a soltura.
    ///
    /// O QUE MUDA:
    ///  - junta leituras DISTINTAS (dedupe por stamp) numa janela `dwell`;
    ///  - `not_before` descarta o que foi visto ANTES de o braco parar. Sem
    ///    isso a "re-deteccao" de perto podia devolver, legitimamente, a
    ///    medida tirada de longe: uma leitura de ate 1 s atras passa no teste
    ///    de idade. Mesma defesa que observeTableObstacles ja usa;
    ///  - mediana por componente (imune a outlier, ao contrario da media);
    ///  - a rotacao devolvida e' a da amostra cujo yaw e' a mediana dos yaws
    ///    (medoide), para nao inventar uma orientacao que nenhuma leitura viu
    ///    e preservar a normalizacao de yaw feita rio abaixo;
    ///  - dispersao acima de `max_spread` = tag sendo vista mal (angulo
    ///    rasante, borrao, oclusao parcial): recusa em vez de entregar um
    ///    numero ruim com cara de bom.
    ///
    /// Devolve false em cancelamento, timeout ou dispersao alta.
    bool sampleTagTransformMedian(
        const std::string & reference_frame,
        const std::string & tag_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::chrono::milliseconds timeout,
        const std::chrono::milliseconds dwell,
        const std::optional<rclcpp::Time> & not_before,
        const std::size_t min_samples,
        const double max_spread_m,
        const std::string & cycle_name)
    {
        std::vector<geometry_msgs::msg::TransformStamped> samples;
        rclcpp::Time last_stamp(0, 0, this->get_clock()->get_clock_type());

        // `timeout` e' a espera ate a tag APARECER; `dwell` e' a janela de
        // coleta que comeca na primeira leitura valida. Sem essa separacao,
        // uma tag que demora a ser vista gastaria a janela inteira esperando.
        const auto hard_deadline = std::chrono::steady_clock::now() + timeout;
        std::optional<std::chrono::steady_clock::time_point> collect_until;
        while (std::chrono::steady_clock::now() < hard_deadline) {
            if (cancellationRequested()) {
                RCLCPP_WARN(get_logger(), "[%s] cancelado durante a amostragem da tag", cycle_name.c_str());
                return false;
            }
            try {
                const geometry_msgs::msg::TransformStamped tf =
                    getTagTransform(reference_frame, tag_frame);
                const rclcpp::Time stamp(tf.header.stamp);
                const double age = (this->get_clock()->now() - stamp).seconds();
                const bool nova = samples.empty() || stamp > last_stamp;
                const bool recente = age <= max_tag_age_sec_ && age >= kMinTagAgeSec;
                const bool pos_parada = !not_before || stamp >= *not_before;
                if (nova && recente && pos_parada) {
                    samples.push_back(tf);
                    last_stamp = stamp;
                    if (!collect_until) {
                        collect_until = std::chrono::steady_clock::now() + dwell;
                    }
                }
            } catch (const tf2::TransformException &) {
                // sem TF ainda: continua tentando ate o fim da espera
            }
            if (collect_until && std::chrono::steady_clock::now() >= *collect_until) {
                break;
            }
            if (!sleepInterruptibly(std::chrono::milliseconds(30))) {
                return false;
            }
        }

        if (samples.size() < min_samples) {
            RCLCPP_WARN(
                get_logger(),
                "[%s] so %zu leitura(s) distinta(s) de %s em %ld ms de janela (minimo %zu) — "
                "medida nao confiavel.",
                cycle_name.c_str(), samples.size(), tag_frame.c_str(),
                static_cast<long>(dwell.count()), min_samples);
            return false;
        }

        auto median = [](std::vector<double> v) {
                std::sort(v.begin(), v.end());
                const std::size_t n = v.size();
                return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
            };

        std::vector<double> xs, ys, zs, yaws;
        xs.reserve(samples.size());
        ys.reserve(samples.size());
        zs.reserve(samples.size());
        yaws.reserve(samples.size());
        for (const auto & tf : samples) {
            xs.push_back(tf.transform.translation.x);
            ys.push_back(tf.transform.translation.y);
            zs.push_back(tf.transform.translation.z);
            yaws.push_back(
                manip_task_execution::projectedFrameYaw(
                    Eigen::Quaterniond(
                        tf.transform.rotation.w, tf.transform.rotation.x,
                        tf.transform.rotation.y, tf.transform.rotation.z)
                    .toRotationMatrix()));
        }
        const double mx = median(xs);
        const double my = median(ys);
        const double mz = median(zs);

        // Dispersao: maior afastamento de uma leitura em relacao a mediana.
        double spread_xy = 0.0;
        double spread_z = 0.0;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            spread_xy = std::max(spread_xy, std::hypot(xs[i] - mx, ys[i] - my));
            spread_z = std::max(spread_z, std::abs(zs[i] - mz));
        }
        if (max_spread_m > 0.0 && std::max(spread_xy, spread_z) > max_spread_m) {
            RCLCPP_WARN(
                get_logger(),
                "[%s] %s com dispersao alta (xy %.1f mm, z %.1f mm > %.1f mm) em %zu leituras — "
                "a camera esta vendo a tag mal.",
                cycle_name.c_str(), tag_frame.c_str(), spread_xy * 1000.0, spread_z * 1000.0,
                max_spread_m * 1000.0, samples.size());
            return false;
        }

        // Yaw: mediana desembrulhada em torno da primeira leitura (evita que
        // +179 e -179 graus produzam uma mediana no lado oposto do circulo).
        const double yaw_ref = yaws.front();
        std::vector<double> yaw_unwrapped;
        yaw_unwrapped.reserve(yaws.size());
        for (const double y : yaws) {
            double d = y - yaw_ref;
            while (d > M_PI) { d -= 2.0 * M_PI; }
            while (d < -M_PI) { d += 2.0 * M_PI; }
            yaw_unwrapped.push_back(d);
        }
        const double yaw_med = yaw_ref + median(yaw_unwrapped);

        std::size_t medoid = 0;
        double best_dy = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < yaws.size(); ++i) {
            double d = std::abs(yaw_ref + yaw_unwrapped[i] - yaw_med);
            if (d < best_dy) {
                best_dy = d;
                medoid = i;
            }
        }

        out_tf = samples[medoid];
        out_tf.transform.translation.x = mx;
        out_tf.transform.translation.y = my;
        out_tf.transform.translation.z = mz;

        RCLCPP_INFO(
            get_logger(),
            "[%s] %s por MEDIANA de %zu leituras: [%.4f %.4f %.4f] yaw=%.3f "
            "(dispersao xy %.1f mm, z %.1f mm)",
            cycle_name.c_str(), tag_frame.c_str(), samples.size(), mx, my, mz, yaw_med,
            spread_xy * 1000.0, spread_z * 1000.0);
        return true;
    }

    // moveToTarget (setPoseTarget + fallback setApproximateJointValueTarget)
    // REMOVIDO em 2026-08-17: o fallback aproximado e o anti-padrao que ja
    // fechou garra no vazio no pick. A entrega em alvo TF agora usa a IK
    // custom abaixo — pedido do operador ("todas as IKs viram a custom").

    /// Aproximacao final da entrega em alvo TF (ct*/tag_*) pela IK custom
    /// (kDown, j5 alinhado ao yaw do frame alvo). Tentativa UNICA, sem
    /// fallback para o MoveIt: falhou, o goal falha com o bloco na garra
    /// (contrato falha_com_bloco_na_garra do chamador).
    /// `target_tf` PRECISA estar no frame da base do braco
    /// (ik_reference_frame_) e ja vir com o container_place_z_offset_ somado.
    bool approachPlaceTargetCustomIk(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const geometry_msgs::msg::TransformStamped & target_tf,
        const std::string & label)
    {
        const Eigen::Vector3d target(
            target_tf.transform.translation.x,
            target_tf.transform.translation.y,
            target_tf.transform.translation.z);

        std::array<double, 5> q{};
        if (!manip_task_execution::solveIk(
                target,
                manip_task_execution::ToolDirection::kDown,
                0.0,
                q))
        {
            RCLCPP_ERROR(
                get_logger(),
                "[PLACE] IK propria nao achou solucao para [%.3f %.3f %.3f] "
                "em %s (%s).",
                target.x(), target.y(), target.z(),
                ik_reference_frame_.c_str(), label.c_str());
            speak("!Nao posicionei o braco para a entrega");
            return false;
        }

        // O TCP esta no eixo do joint5: trocar q5 pos-solve nao move a
        // ponta, so alinha a linha dos dedos ao yaw do alvo.
        const double target_yaw = manip_task_execution::projectedFrameYaw(
            Eigen::Quaterniond(
                target_tf.transform.rotation.w,
                target_tf.transform.rotation.x,
                target_tf.transform.rotation.y,
                target_tf.transform.rotation.z).toRotationMatrix());
        q[4] = manip_task_execution::computeWristForCubeYaw(target_yaw, q[0]);

        RCLCPP_INFO(
            get_logger(),
            "[PLACE] IK custom: alvo [%.3f %.3f %.3f] yaw=%.4f -> j "
            "[%.4f %.4f %.4f %.4f %.4f]",
            target.x(), target.y(), target.z(), target_yaw,
            q[0], q[1], q[2], q[3], q[4]);

        return moveToJointTarget(arm, q, label);
    }

    // =====================================================================
    // Multi-place na mesa comum (2026-08-21)
    //
    // Fluxo: o braco chega a pegar_obj com o bloco -> olha a mesa (TF das
    // tags conhecidas, so as vistas AGORA) + memoria dos slots que o proprio
    // robo ja usou nesta estacao -> pontua as poses nomeadas MesaX/MesaX.N
    // pela distancia a cada obstaculo -> vai para a melhor. Sem folga em
    // nenhuma: (flag) XY livre pela IK custom, senao "menos ruim" com aviso
    // (decisao do operador). A escolha e a UNICA protecao: a garra nao tem
    // geometria de colisao perto do TCP e a planning scene esta vazia — por
    // isso todo re-alvo apos falha parcial passa ANTES por pegar_obj.
    // =====================================================================

    void reloadSlotParameters()
    {
        slot_selection_enabled_ = this->get_parameter("slot_selection_enabled").as_bool();
        slot_table_poses_ = this->get_parameter("slot_table_poses").as_string_array();
        slot_selection_ws_prefixes_ =
            this->get_parameter("slot_selection_ws_prefixes").as_string_array();
        slot_excluded_poses_ = this->get_parameter("slot_excluded_poses").as_string_array();
        slot_obstacle_tag_frames_ =
            this->get_parameter("slot_obstacle_tag_frames").as_string_array();
        slot_observe_dwell_sec_ = this->get_parameter("slot_observe_dwell_sec").as_double();
        slot_observe_max_dz_m_ = this->get_parameter("slot_observe_max_dz_m").as_double();
        slot_observe_min_radial_m_ =
            this->get_parameter("slot_observe_min_radial_m").as_double();
        slot_min_clearance_m_ = this->get_parameter("slot_min_clearance_m").as_double();
        slot_container_clearance_m_ =
            this->get_parameter("slot_container_clearance_m").as_double();
        slot_margin_cap_m_ = this->get_parameter("slot_margin_cap_m").as_double();
        slot_tie_epsilon_m_ = this->get_parameter("slot_tie_epsilon_m").as_double();
        slot_named_pose_error_m_ = this->get_parameter("slot_named_pose_error_m").as_double();
        max_pose_error_m_ = this->get_parameter("max_pose_error_m").as_double();
        slot_memory_enabled_ = this->get_parameter("slot_memory_enabled").as_bool();
        slot_memory_ttl_sec_ = this->get_parameter("slot_memory_ttl_sec").as_double();
        slot_fallback_free_xy_enabled_ =
            this->get_parameter("slot_fallback_free_xy_enabled").as_bool();
        slot_fallback_grid_step_m_ =
            this->get_parameter("slot_fallback_grid_step_m").as_double();
        slot_fallback_wrist_offset_rad_ =
            this->get_parameter("slot_fallback_wrist_offset_rad").as_double();
        slot_observe_empty_gripper_first_ =
            this->get_parameter("slot_observe_empty_gripper_first").as_bool();
        slot_overlap_refuse_margin_m_ =
            this->get_parameter("slot_overlap_refuse_margin_m").as_double();
    }

    static std::string normalizedWs(std::string ws)
    {
        const auto not_space = [](unsigned char c) {return !std::isspace(c);};
        ws.erase(ws.begin(), std::find_if(ws.begin(), ws.end(), not_space));
        ws.erase(std::find_if(ws.rbegin(), ws.rend(), not_space).base(), ws.end());
        for (char & c : ws) {
            c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        }
        return ws;
    }

    /// A escolha de slot so vale para mesa comum de uma WS_*: nunca para
    /// container/tag (TF), prateleira nem para
    /// um goal que ja pede um slot explicito ("Mesa15.2").
    bool slotSelectionApplies(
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
        const std::string ws = normalizedWs(ws_raw);
        if (ws.empty()) {
            return reject("goal sem 'ws' (legado)");
        }
        for (const auto & prefix : slot_selection_ws_prefixes_) {
            if (ws.rfind(normalizedWs(prefix), 0) == 0) {
                return true;
            }
        }
        return reject("ws '" + ws + "' nao e mesa comum (prefixos: WS)");
    }

    static double wrapAngle(double a)
    {
        while (a > M_PI) {a -= 2.0 * M_PI;}
        while (a < -M_PI) {a += 2.0 * M_PI;}
        return a;
    }

    /// Pedido do operador 2026-08-21: no place em mesa o motor 2 (ombro) e o
    /// ULTIMO a se mover — primeiro j1/j3/j4/j5 com o ombro parado (o braco se
    /// arruma por cima da mesa), depois so o j2 desce ate o alvo. Sem estado
    /// atual, cai no movimento unico.
    /// Sequencia de recolhimento para pegar_obj:
    /// posiciona j2..j5 com a base (j1) parada e gira j1 somente no fim.
    /// Assim, depois que o bloco ja esta na garra, o braco nao o varre pela
    /// mesa enquanto ainda esta estendido. Sem joint_states, mantem o
    /// movimento unico como fallback seguro.
    bool moveToJointTargetJoint1Last(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q,
        const std::string & label)
    {
        if (!armStateAvailable(arm)) {
            RCLCPP_WARN(get_logger(), "[%s] sem estado atual — movimento unico.", label.c_str());
            return moveToJointTarget(arm, q, label);
        }
        const std::vector<double> cur = currentArmJoints(arm);
        if (cur.size() < 5) {
            RCLCPP_WARN(get_logger(), "[%s] estado atual incompleto — movimento unico.", label.c_str());
            return moveToJointTarget(arm, q, label);
        }

        std::array<double, 5> first = q;
        first[0] = cur[0];
        bool other_joint_moves = false;
        for (std::size_t i = 1; i < first.size(); ++i) {
            other_joint_moves = other_joint_moves || std::abs(first[i] - cur[i]) > 1e-3;
        }
        if (other_joint_moves && !moveToJointTarget(arm, first, label + " [j1 parada]")) {
            return false;
        }
        return moveToJointTarget(arm, q, label + " [j1 por ultimo]");
    }

    bool moveToJointTargetJoint2Last(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q,
        const std::string & label)
    {
        const auto state = arm->getCurrentState(2.0);
        std::vector<double> cur;
        if (state) {
            state->copyJointGroupPositions(arm->getName(), cur);
        }
        if (cur.size() < 5) {
            RCLCPP_WARN(get_logger(), "[%s] sem estado atual — movimento unico (j2 junto).", label.c_str());
            return moveToJointTarget(arm, q, label);
        }
        std::array<double, 5> first = q;
        first[1] = cur[1];
        if (std::abs(first[1] - q[1]) > 1e-3) {
            if (!moveToJointTarget(arm, first, label + " [j2 parado]")) {
                return false;
            }
        }
        return moveToJointTarget(arm, q, label + " [j2 por ultimo]");
    }

    /// Desloca `target` (x,y) para um dos candidatos de
    /// container_slot_offsets_{long,short}_m, expressos no eixo longo/curto do
    /// container (yaw do frame). Sem bloco anterior na memoria: candidato 0.
    /// Com blocos: o candidato mais longe do bloco mais proximo — robusto ao
    /// sinal do yaw (pode virar 180 graus entre deteccoes) e a onde o 1o caiu.
    /// 2026-11-25: correcao de z do alvo do container para a table_pose
    /// (prefixo mais longo de container_z_extra_mesas); 0 se nenhuma casa.
    double containerZExtraForTable(const std::string & table_pose)
    {
        return zExtraForTable(
            table_pose, "container_z_extra_mesas", "container_z_extra_m", "CONTAINER");
    }

    /// 2026-11-26: o mesmo para o place no TAMPO (superficie livre).
    /// Cota do tampo (frame do IK) para o place na superficie: a MEDIDA no
    /// docking quando existe e e' plausivel; senao a pose ensinada (+ a correcao
    /// por mesa surface_z_extra_*, que so' existe para compensar a pose).
    /// Devolve o alvo do TCP (tampo + cubo + folga + extra) e loga a origem.
    double surfaceTargetZ(double tabletop_pose, const std::string & table_pose, double * tampo_out)
    {
        *tampo_out = tabletop_pose;
        const double base = cube_height_m_ + surface_drop_clearance_m_;
        const double h = measured_table_h_.load();
        if (this->get_parameter("surface_usar_altura_medida").as_bool() && std::isfinite(h)) {
            const std::string floor_frame = this->get_parameter("surface_floor_frame").as_string();
            try {
                // Chao = origem do base_footprint; z dele no frame do IK (URDF).
                const auto tf = tf_buffer_->lookupTransform(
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

    double surfaceZExtraForTable(const std::string & table_pose)
    {
        return zExtraForTable(
            table_pose, "surface_z_extra_mesas", "surface_z_extra_m", "SUPERFICIE");
    }

    double zExtraForTable(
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

    std::vector<Eigen::Vector2d> containerSlotCandidates(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & frame,
        double frame_yaw,
        const Eigen::Vector3d & target,
        double * extra_z_out = nullptr)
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
        const std::string ws = normalizedWs(goal_handle->get_goal()->ws);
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

    /// Como moveToJointTargetJoint2Last, mas segurando ombro (j2) E cotovelo
    /// (j3): primeiro base/punho (j1, j4, j5) com o braco na altura atual, so'
    /// depois j2+j3 juntos. Evita que o cotovelo abaixe o TCP enquanto a base
    /// ainda gira (esbarrou na parede do container em 25/08).
    bool moveToJointTargetJoints23Last(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q,
        const std::string & label)
    {
        const auto state = arm->getCurrentState(2.0);
        std::vector<double> cur;
        if (state) {
            state->copyJointGroupPositions(arm->getName(), cur);
        }
        if (cur.size() < 5) {
            RCLCPP_WARN(get_logger(), "[%s] sem estado atual — movimento unico (j2/j3 juntos).", label.c_str());
            return moveToJointTarget(arm, q, label);
        }
        std::array<double, 5> first = q;
        first[1] = cur[1];
        first[2] = cur[2];
        if (std::abs(first[1] - q[1]) > 1e-3 || std::abs(first[2] - q[2]) > 1e-3) {
            if (!moveToJointTarget(arm, first, label + " [j2/j3 parados]")) {
                return false;
            }
        }
        return moveToJointTarget(arm, q, label + " [j2/j3 por ultimo]");
    }

    /// Inverso de moveToJointTargetJoints23Last: primeiro ombro+cotovelo (j2,
    /// j3) com base/punho parados (sobe na vertical), depois j1/j4/j5.
    bool moveToJointTargetJoints23First(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::array<double, 5> & q,
        const std::string & label)
    {
        const auto state = arm->getCurrentState(2.0);
        std::vector<double> cur;
        if (state) {
            state->copyJointGroupPositions(arm->getName(), cur);
        }
        if (cur.size() < 5) {
            RCLCPP_WARN(get_logger(), "[%s] sem estado atual — movimento unico.", label.c_str());
            return moveToJointTarget(arm, q, label);
        }
        std::array<double, 5> first{cur[0], q[1], q[2], cur[3], cur[4]};
        if (std::abs(first[1] - cur[1]) > 1e-3 || std::abs(first[2] - cur[2]) > 1e-3) {
            if (!moveToJointTarget(arm, first, label + " [so j2/j3]")) {
                return false;
            }
        }
        return moveToJointTarget(arm, q, label + " [resto]");
    }

    /// Juntas j1..j5 de uma pose nomeada do SRDF (false se faltar alguma).
    bool namedPoseJoints(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & name,
        std::array<double, 5> & q) const
    {
        static const std::array<const char *, 5> kJoints{
            "manip_joint1", "manip_joint2", "manip_joint3", "manip_joint4", "manip_joint5"};
        const std::map<std::string, double> jv = arm->getNamedTargetValues(name);
        for (std::size_t i = 0; i < kJoints.size(); ++i) {
            const auto it = jv.find(kJoints[i]);
            if (it == jv.end()) {
                return false;
            }
            q[i] = it->second;
        }
        return true;
    }

    /// Poses nomeadas do SRDF que pertencem a mesa `base` (base, base.1,
    /// base.2, ...), com a FK do TCP no frame da base do braco. Nunca decide
    /// pelo sufixo: na Mesa5 o .1 e a ESQUERDA e o .2 a direita, ao contrario
    /// das outras. Rejeita a familia "de costas" (q3<0 ou q1 longe do azimute
    /// do alvo), o mesmo criterio do require_forward da IK custom.
    std::vector<TableSlotCandidate> enumerateTableSlots(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base,
        std::string * error) const
    {
        static const std::array<const char *, 5> kJoints{
            "manip_joint1", "manip_joint2", "manip_joint3", "manip_joint4", "manip_joint5"};

        std::vector<TableSlotCandidate> out;
        const std::vector<std::string> names = arm->getNamedTargets();
        for (const std::string & name : names) {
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
                    get_logger(), "[SLOT] %s sem as 5 juntas no SRDF — ignorada.",
                    name.c_str());
                continue;
            }

            Eigen::Matrix3d rot;
            manip_task_execution::forwardKinematics(
                c.q, manip_task_execution::ArmModel{}, c.p, rot);

            const double azimuth = std::atan2(c.p.y(), c.p.x());
            const double dq1 = wrapAngle(c.q[0] - azimuth);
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

    double clearanceForFrame(const std::string & frame) const
    {
        const bool container = frame.rfind("ct_", 0) == 0 || isContainerTarget(frame);
        return container ? slot_container_clearance_m_ : slot_min_clearance_m_;
    }

    /// Olha a mesa pelo TF: para cada frame conhecido, a transform mais
    /// recente SEM esperar (TimePointZero, sem timeout) e so se foi vista
    /// agora (max_tag_age_sec_). Janela curta para nao depender de um unico
    /// quadro. `not_before` descarta deteccoes de antes de o braco parar
    /// (com 0,3 s de tolerancia: tag vista na chegada e depois ocluida pelo
    /// bloco ainda vale). Devolve false so em cancelamento.
    bool observeTableObstacles(
        const std::string & carried_tag,
        const Eigen::Vector3d & center_p,
        const std::optional<rclcpp::Time> & not_before,
        std::map<std::string, TableObstacle> & out)
    {
        waitForCameraStream("PLACE slot");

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
                if (!tf_buffer_->canTransform(ik_reference_frame_, frame, tf2::TimePointZero)) {
                    continue;
                }
                geometry_msgs::msg::TransformStamped tf;
                try {
                    tf = tf_buffer_->lookupTransform(
                        ik_reference_frame_, frame, tf2::TimePointZero);
                } catch (const tf2::TransformException &) {
                    continue;
                }
                const rclcpp::Time stamp(tf.header.stamp);
                const double age = (now - stamp).seconds();
                if (age > max_tag_age_sec_ || age < kMinTagAgeSec) {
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
    void addMemoryObstacles(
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

    double marginAt(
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

    /// Indice do melhor candidato (maior margem); empate dentro de epsilon
    /// fica com quem vem antes na lista (centro primeiro). `skip` exclui um
    /// indice (para achar o 2o melhor).
    int bestCandidate(const std::vector<TableSlotCandidate> & c, int skip = -1) const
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

    std::string sideOf(const Eigen::Vector3d & p) const
    {
        // X do frame da base do braco: +X = direita do robo (convencao do
        // tag_direita em moveToPlaceTarget).
        if (p.x() > 0.05) {return "a direita";}
        if (p.x() < -0.05) {return "a esquerda";}
        return "no centro";
    }

    /// Onde a ponta realmente parou, pela FK das juntas atuais (mesmo modelo
    /// da IK; nao depende do TF tcp da Pi). Devolve o erro 3D ou -1 sem estado.
    double tcpErrorByFk(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const Eigen::Vector3d & target,
        Eigen::Vector3d * actual = nullptr) const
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

    /// Vai a uma pose nomeada de slot e confere a chegada. Fora da tolerancia:
    /// reenvia o MESMO alvo uma vez; ainda fora = WARN e segue (nunca aborta
    /// com o bloco na garra). Devolve false so se plan/execute falhou.
    bool goToNamedSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const TableSlotCandidate & slot,
        const std::map<std::string, TableObstacle> & obstacles,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        publishStage(goal_handle, "going_table_slot");
        if (!moveToJointTargetJoint2Last(arm, slot.q, "go slot " + slot.name)) {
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
                    RCLCPP_WARN(get_logger(), "[SLOT] sem joint_states para conferir a chegada em %s — tentando de novo.", slot.name.c_str());
                    continue;
                }
                RCLCPP_ERROR(get_logger(), "[SLOT] sem joint_states em %s — soltando SEM conferir a chegada.", slot.name.c_str());
                speak("Nao conferi a ponta antes de soltar");
                return true;
            }
            RCLCPP_INFO(
                get_logger(),
                "[SLOT] %s: ponta em [%.3f %.3f %.3f], alvo [%.3f %.3f %.3f], erro %.1f cm (max %.1f)",
                slot.name.c_str(), actual.x(), actual.y(), actual.z(),
                slot.p.x(), slot.p.y(), slot.p.z(), err * 100.0,
                slot_named_pose_error_m_ * 100.0);
            if (err <= slot_named_pose_error_m_) {
                return true;
            }
            if (attempt == 0) {
                RCLCPP_WARN(get_logger(), "[SLOT] fora da tolerancia — reenviando %s uma vez.", slot.name.c_str());
                publishStage(goal_handle, "going_table_slot_retry");
                arm->setStartStateToCurrentState();
                arm->setNamedTarget(slot.name);
                if (!planAndExecute(arm, "re-go slot " + slot.name)) {
                    return false;
                }
            }
        }
        // Fora da tolerancia duas vezes: a margem que vale e a da posicao
        // REAL da ponta. Slot que era livre e virou ocupado = nao soltar aqui
        // (o chamador sobe a pegar_obj e tenta o proximo).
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
            "[SLOT] %s ainda fora da tolerancia apos reenvio (margem real %+.1f cm) — soltando assim mesmo.",
            slot.name.c_str(), real_margin * 100.0);
        speak("A ponta parou um pouco fora do ponto");
        return true;
    }

    /// Ultimo recurso: XY livre dentro do envelope das poses ensinadas (bbox
    /// dos candidatos; Z da pose central, folga validada sobre o tampo).
    /// Aceita se melhorar a margem do melhor slot em >= 2 cm, qualquer sinal,
    /// e se a IK custom (frontal) for factivel — testando os melhores pontos
    /// em ordem, porque perto da borda do envelope pode nao haver solucao.
    bool planFreeXy(
        const std::vector<TableSlotCandidate> & candidates,
        const std::map<std::string, TableObstacle> & obstacles,
        double best_named_margin,
        std::array<double, 5> * q_out,
        Eigen::Vector3d * p_out,
        double * margin_out) const
    {
        // Envelope = o ARCO das poses ensinadas: anel radial [r_min, r_max]
        // (+3 cm de banda) e faixa azimutal entre os candidatos extremos. Um
        // bbox retangular incluiria pontos ate 11 cm mais perto/longe do robo
        // do que qualquer pose validada.
        double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
        double rmin = 1e9, rmax = -1e9, azmin = 1e9, azmax = -1e9;
        for (const auto & c : candidates) {
            xmin = std::min(xmin, c.p.x()); xmax = std::max(xmax, c.p.x());
            ymin = std::min(ymin, c.p.y()); ymax = std::max(ymax, c.p.y());
            const double r = std::hypot(c.p.x(), c.p.y());
            const double az = std::atan2(c.p.y(), c.p.x());
            rmin = std::min(rmin, r); rmax = std::max(rmax, r);
            azmin = std::min(azmin, az); azmax = std::max(azmax, az);
        }
        constexpr double kRadialBand = 0.03;
        const double z = candidates.front().p.z();   // centro (lista ordenada)
        const double step = std::max(0.005, slot_fallback_grid_step_m_);

        struct Pt {Eigen::Vector3d p; double margin;};
        std::vector<Pt> grid;
        for (double x = xmin; x <= xmax + 1e-9; x += step) {
            for (double y = ymin; y <= ymax + 1e-9; y += step) {
                const double r = std::hypot(x, y);
                const double az = std::atan2(y, x);
                if (r < rmin - kRadialBand || r > rmax + kRadialBand ||
                    az < azmin || az > azmax)
                {
                    continue;
                }
                const Eigen::Vector3d p(x, y, z);
                const double m = marginAt(p, obstacles);
                if (m >= best_named_margin + 0.02) {
                    grid.push_back({p, m});
                }
            }
        }
        if (grid.empty()) {
            return false;
        }
        std::sort(grid.begin(), grid.end(), [](const Pt & a, const Pt & b) {return a.margin > b.margin;});

        constexpr std::size_t kMaxIkTries = 10;
        for (std::size_t i = 0; i < grid.size() && i < kMaxIkTries; ++i) {
            std::array<double, 5> q{};
            if (!manip_task_execution::solveIk(
                    grid[i].p, manip_task_execution::ToolDirection::kDown, 0.0, q))
            {
                continue;
            }
            // Linha dos dedos como nas poses ensinadas (q5 do centro) mais
            // o offset de teste; trocar q5 nao move a ponta.
            q[4] = candidates.front().q[4] + slot_fallback_wrist_offset_rad_;
            *q_out = q;
            *p_out = grid[i].p;
            *margin_out = grid[i].margin;
            return true;
        }
        return false;
    }

    /// Caminho completo da mesa comum com escolha de slot. Devolve false
    /// apenas em falha de movimento com o bloco na garra (o chamador marca
    /// falha_com_bloco_na_garra).
    bool placeWithSlotSelection(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        const std::string & ws,
        const std::string & carried_tag,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        std::string enum_error;
        std::vector<TableSlotCandidate> candidates =
            enumerateTableSlots(arm, table_pose, &enum_error);
        if (candidates.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "[SLOT] %s — caindo na pose unica legada '%s'.",
                enum_error.c_str(), table_pose.c_str());
            speak("~Indo para a pose de entrega " + spokenTargetName(table_pose));
            std::array<double, 5> q{};
            if (namedPoseJoints(arm, table_pose, q)) {
                return moveToJointTargetJoint2Last(arm, q, "go " + table_pose);
            }
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget(table_pose);
            return planAndExecute(arm, "go " + table_pose);
        }
        for (const auto & c : candidates) {
            RCLCPP_INFO(
                get_logger(),
                "[SLOT] candidato %-10s %s x=%+.3f y=%.3f z=%+.3f (%s)",
                c.name.c_str(), c.is_center ? "[centro]" : "        ",
                c.p.x(), c.p.y(), c.p.z(), sideOf(c.p).c_str());
        }

        // 1) Olhar a mesa (+ o que ja foi visto de garra vazia, + memoria).
        publishStage(goal_handle, "observing_table");
        speak("~Olhando a mesa antes de soltar");
        std::map<std::string, TableObstacle> obstacles = early_obstacles_;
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

        const std::size_t n_obs = obstacles.size();
        if (n_obs == 0) {
            speak("Mesa livre, entregando no centro");
        } else if (best.margin >= 0.0) {
            speak("Vi " + std::to_string(n_obs) + " objeto" + (n_obs > 1 ? "s" : "") +
                " na mesa, entregando " + sideOf(best.p));
        }

        // 3) Pose escolhida (e, se falhar, a 2a melhor — sempre subindo a
        //    pegar_obj antes). Cada tentativa passa pelo mesmo tratamento de
        //    "sem folga" (XY livre por flag / menos ruim com aviso / recusa
        //    opcional por sobreposicao fisica).
        if (tryPlaceAtSlot(arm, best, candidates, obstacles, table_pose, goal_handle)) {
            return true;
        }
        if (cancellationRequested() || last_place_failure_reason_ == "sem_espaco_na_mesa") {
            return false;
        }
        if (second_i < 0) {
            return false;
        }
        const TableSlotCandidate & second = candidates[static_cast<std::size_t>(second_i)];
        RCLCPP_WARN(
            get_logger(),
            "[SLOT] falhou em %s — subindo a pegar_obj e tentando %s (margem %+.1f cm).",
            best.name.c_str(), second.name.c_str(), second.margin * 100.0);
        publishStage(goal_handle, "recovering_pegar_obj");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (!planAndExecute(arm, "recover pegar_obj before 2nd slot")) {
            return false;
        }
        return tryPlaceAtSlot(arm, second, candidates, obstacles, table_pose, goal_handle);
    }

    /// Leva o bloco ao slot `slot` (braco em pegar_obj). Se o slot nao tem
    /// folga: com a flag, tenta primeiro um XY livre que melhore a margem;
    /// senao (decisao do operador) vai ao "menos ruim" avisando — a menos que
    /// a margem indique sobreposicao fisica e slot_overlap_refuse_margin_m
    /// esteja ligado, caso em que recusa soltar (sem_espaco_na_mesa).
    /// Devolve false em falha de movimento (chamador decide o retry).
    bool tryPlaceAtSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const TableSlotCandidate & slot,
        const std::vector<TableSlotCandidate> & candidates,
        const std::map<std::string, TableObstacle> & obstacles,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        if (slot.margin < 0.0) {
            if (slot_fallback_free_xy_enabled_) {
                speak("Mesa cheia, calculando um ponto livre");
                std::array<double, 5> q{};
                Eigen::Vector3d p;
                double m = 0.0;
                if (planFreeXy(candidates, obstacles, slot.margin, &q, &p, &m)) {
                    RCLCPP_INFO(
                        get_logger(),
                        "[SLOT] XY livre [%+.3f %.3f %+.3f] margem %+.1f cm -> j [%.4f %.4f %.4f %.4f %.4f]",
                        p.x(), p.y(), p.z(), m * 100.0, q[0], q[1], q[2], q[3], q[4]);
                    publishStage(goal_handle, "place_free_xy");
                    bool ok = moveToJointTargetJoint2Last(arm, q, "place free xy " + table_pose);
                    if (ok) {
                        if (!sleepInterruptibly(std::chrono::milliseconds(300))) {
                            return false;
                        }
                        const double err = tcpErrorByFk(arm, p);
                        if (err < 0.0) {
                            RCLCPP_WARN(get_logger(), "[SLOT] XY livre: sem joint_states para conferir a chegada — soltando sem verificacao.");
                            speak("Nao conferi a ponta antes de soltar");
                        } else if (err > max_pose_error_m_) {
                            ok = false;
                            RCLCPP_WARN(get_logger(), "[SLOT] XY livre: ponta a %.1f cm do alvo (max %.1f).", err * 100.0, max_pose_error_m_ * 100.0);
                        }
                    }
                    if (ok) {
                        last_slot_decision_ = SlotDecision{"free_xy", table_pose, p, m, std::nullopt};
                        return true;
                    }
                    // Recuperar SEMPRE por cima: subir a pegar_obj antes de
                    // qualquer outro alvo na mesa.
                    publishStage(goal_handle, "place_free_xy_recover");
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    if (!planAndExecute(arm, "recover pegar_obj after free xy")) {
                        return false;
                    }
                } else {
                    RCLCPP_WARN(get_logger(), "[SLOT] nenhum XY livre melhora a margem em 2 cm com IK factivel.");
                }
            }
            if (slot.margin < slot_overlap_refuse_margin_m_) {
                // Margem tao negativa que os corpos se sobrepoem (cubo em
                // cima de cubo). Ligado por parametro; default desligado para
                // respeitar a decisao "coloca no menos ruim".
                RCLCPP_ERROR(
                    get_logger(),
                    "[SLOT] RECUSADO: %s com margem %+.1f cm (< %+.1f) = sobreposicao fisica — nao solto.",
                    slot.name.c_str(), slot.margin * 100.0, slot_overlap_refuse_margin_m_ * 100.0);
                speak("!Sem espaco na mesa, nao vou soltar aqui");
                last_place_failure_reason_ = "sem_espaco_na_mesa";
                return false;
            }
            RCLCPP_WARN(
                get_logger(),
                "[SLOT] SEM FOLGA: %s com margem %+.1f cm — entregando no ponto menos ocupado (decisao do operador).",
                slot.name.c_str(), slot.margin * 100.0);
            speak("Sem folga na mesa, entregando no ponto menos ocupado");
        }

        if (!goToNamedSlot(arm, slot, obstacles, goal_handle)) {
            return false;
        }
        last_slot_decision_ = SlotDecision{slot.name, table_pose, slot.p, slot.margin, std::nullopt};
        return true;
    }

    /// Grava na memoria onde o bloco foi solto (posicao FK real da ponta).
    void recordSlotUsed(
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

    // =====================================================================
    // SUPERFICIE LIVRE (2026-10-19): soltar num ponto (x, y) livre do tampo,
    // escolhido pela camera + regras do rulebook 4.4 (ver
    // surface_place_planner.hpp e workstation_surface_node.py).
    //
    // Fluxo (braco em pegar_obj com o bloco):
    //   1. publica a cota do tampo (/manip/table_plane_z) e liga a observacao
    //      (/manip/surface_observe = true zera a grade do no de superficie);
    //   2. para cada pose de observacao: para, espera frames novos, le as
    //      tags/containers por TF e a memoria de slots (viram circulos de
    //      obstaculo), pega a grade fundida e roda o planejador; com
    //      surface_observe_lazy para na 1a vista com plano completo;
    //   3. IK propria nos melhores candidatos (escada 0/15/30 graus, alvo e
    //      elevacao); nenhum resolve => kUnreachable (fila de alcance);
    //   4. volta a pegar_obj se saiu de la, sobe para a elevacao (j1/j4/j5
    //      primeiro, j2/j3 por ultimo), desce na vertical, confere a chegada
    //      por FK; soltar/subir/recolher ficam com runPlaceCycle
    //      (stack_lift_q_ = elevacao).
    // Toda saida sem entrega que nao e' falha de movimento deixa o braco em
    // pegar_obj (ou surface_arm_moved_ ligado para quem chama recolher).
    // =====================================================================
    enum class SurfaceOutcome
    {
        kOk, kNotAvailable, kTableNotSeen, kNoSpace, kUnreachable, kMoveFailed, kArrivalFailed
    };

    static std::string surfaceFailReason(SurfaceOutcome out)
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

    void reloadSurfaceParameters()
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
        surface_wall_lidar_enabled_ = this->get_parameter("surface_wall_lidar_enabled").as_bool();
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
        surface_fallback_legacy_slots_ = this->get_parameter("surface_fallback_legacy_slots").as_bool();
        surface_front_prior_mode_ = this->get_parameter("surface_front_prior_mode").as_string();
        surface_grid_color_topic_ = this->get_parameter("surface_grid_color_topic").as_string();
        surface_replan_color_enabled_ = this->get_parameter("surface_replan_color_enabled").as_bool();
        surface_island_max_cells_ = static_cast<int>(this->get_parameter("surface_island_max_cells").as_int());
    }

    void publishSurfaceObserve(bool on)
    {
        if (!surface_observe_pub_) {
            return;
        }
        std_msgs::msg::Bool msg;
        msg.data = on;
        surface_observe_pub_->publish(msg);
    }

    void publishTablePlaneZ(double tabletop_z)
    {
        if (!table_plane_z_pub_) {
            return;
        }
        std_msgs::msg::Float64 msg;
        msg.data = tabletop_z;
        table_plane_z_pub_->publish(msg);
    }

    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latestSurfaceGrid(std::uint64_t * count = nullptr)
    {
        std::lock_guard<std::mutex> lock(surface_mutex_);
        if (count) {*count = surface_grid_count_;}
        return latest_surface_grid_;
    }

    nav_msgs::msg::OccupancyGrid::ConstSharedPtr latestSurfaceGridColor()
    {
        std::lock_guard<std::mutex> lock(surface_mutex_);
        return latest_surface_grid_color_;
    }

    /// Espera `min_frames` grades novas (contador) cuja estampa seja posterior
    /// a `not_before` (braco parado). false em timeout/cancel (quem chama
    /// decide; a grade que houver ainda e' usada).
    bool waitForSurfaceFrames(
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

    static manip_task_execution::SurfaceGrid toSurfaceGrid(const nav_msgs::msg::OccupancyGrid & msg)
    {
        return manip_task_execution::makeSurfaceGrid(
            msg.info.origin.position.x, msg.info.origin.position.y, msg.info.resolution,
            static_cast<int>(msg.info.width), static_cast<int>(msg.info.height), msg.data);
    }

    /// Raio FISICO (m) de um obstaculo de TF/memoria para o planejador: cubo
    /// (meia diagonal) ou container (meia diagonal de 170 x 105 mm);
    /// memoria ganha +1 cm pelo erro de re-docking.
    double surfaceObstacleRadius(const TableObstacle & ob) const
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
    std::vector<std::pair<double, double>> lidarPointsInArmFrame()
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
            tf = tf_buffer_->lookupTransform(ik_reference_frame_, scan->header.frame_id, tf2::TimePointZero);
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
    std::optional<double> frontFromLidar(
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

    struct SurfaceChoice
    {
        manip_task_execution::SurfaceCandidate cand;
        std::array<double, 5> q{};
        std::array<double, 5> q_lift{};
        double tilt{0.0};
        Eigen::Vector3d target{0.0, 0.0, 0.0};
    };

    SurfaceOutcome placeWithSurfacePlanner(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        const std::string & ws,
        const std::string & carried_tag,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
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
            if (namedPoseJoints(arm, table_pose, q_named)) {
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
        if (surface_front_lidar_enabled_ || surface_wall_lidar_enabled_) {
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
        speak("~Olhando a mesa para achar um lugar livre");
        waitForCameraStream("PLACE superficie");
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
                if (!planAndExecute(arm, "surface observe " + pose)) {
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
            std::map<std::string, TableObstacle> obstacles = early_obstacles_;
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
            // Paredes pelo LiDAR (opt-in): so' acrescenta.
            if (surface_wall_lidar_enabled_ && p.table_seen) {
                const auto & pts = lidar_pts;
                if (!pts.empty()) {
                    const double front_y = p.front.found ? p.front.y0 : surface_front_fallback_y_m_;
                    std::optional<double> lx, rx;
                    if (p.left.found) {lx = p.left.x;}
                    if (p.right.found) {rx = p.right.x;}
                    const auto walls = manip_task_execution::detectSideWalls(
                        pts, front_y, lx, rx, manip_task_execution::SideWallParams{});
                    bool changed = false;
                    if (walls.right_found && !rules.wall_right_x) {
                        rules.wall_right = true;
                        rules.wall_right_x = walls.right_x;
                        changed = true;
                        RCLCPP_WARN(get_logger(), "[SUPERFICIE] LiDAR: parede a DIREITA em x=%.3f (%d pts).", walls.right_x, walls.right_points);
                    }
                    if (walls.left_found && !rules.wall_left_x) {
                        rules.wall_left = true;
                        rules.wall_left_x = walls.left_x;
                        changed = true;
                        RCLCPP_WARN(get_logger(), "[SUPERFICIE] LiDAR: parede a ESQUERDA em x=%.3f (%d pts).", walls.left_x, walls.left_points);
                    }
                    if (changed) {
                        p = manip_task_execution::planSurfacePlacement(grid, rules, extra, opts);
                    }
                }
            }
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
            speak("Nao consegui ver a mesa");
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
                speak("~Olhando de novo so pela cor");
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
            speak("Nao achei lugar livre na mesa");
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
        const std::vector<double> tilts = tiltLadderRad(surface_tilt_ladder_deg_);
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
            if (!planAndExecute(arm, "surface return pegar_obj before approach")) {
                return SurfaceOutcome::kMoveFailed;
            }
            surface_arm_moved_ = false;
        }
        for (std::size_t a = 0; a < feasible.size() && a < 2; ++a) {
            const SurfaceChoice & ch = feasible[a];
            const std::size_t n_obs = static_cast<std::size_t>(plan->n_obstacle > 0 ? 1 : 0);
            (void)n_obs;
            speak("Achei lugar livre, entregando " + sideOf(ch.target));
            publishStage(goal_handle, "surface_approach");
            RCLCPP_INFO(
                get_logger(),
                "[SUPERFICIE] alvo [%.3f %.3f %.3f] (ferramenta a %.0f graus, folga obj %.1f cm, borda %.1f cm, "
                "%.1f cm da frente) — elevacao %.0f mm acima e descida vertical.",
                ch.target.x(), ch.target.y(), ch.target.z(), ch.tilt * 180.0 / M_PI,
                ch.cand.clearance_obstacle_m * 100.0, ch.cand.clearance_edge_m * 100.0,
                ch.cand.depth_from_front_m * 100.0, surface_pre_lift_m_ * 1000.0);
            if (!moveToJointTargetJoints23Last(arm, ch.q_lift, "surface above target")) {
                return SurfaceOutcome::kMoveFailed;
            }
            if (!moveToJointTarget(arm, ch.q, "surface descend")) {
                return SurfaceOutcome::kMoveFailed;
            }
            Eigen::Vector3d actual = ch.target;
            const double err = tcpErrorByFk(arm, ch.target, &actual);
            const double err_xy = err < 0.0 ? -1.0 :
                std::hypot(actual.x() - ch.target.x(), actual.y() - ch.target.y());
            const double err_z = err < 0.0 ? 0.0 : std::abs(actual.z() - ch.target.z());
            if (err < 0.0) {
                RCLCPP_WARN(get_logger(), "[SUPERFICIE] sem joint_states para conferir a chegada — soltando sem conferir.");
                speak("Nao conferi a ponta antes de soltar");
            } else if (err_xy > surface_arrival_xy_tolerance_m_ || err_z > surface_arrival_z_tolerance_m_) {
                RCLCPP_WARN(
                    get_logger(),
                    "[SUPERFICIE] chegada fora da tolerancia (xy %.1f cm > %.1f ou z %.1f cm > %.1f) — subindo.",
                    err_xy * 100.0, surface_arrival_xy_tolerance_m_ * 100.0,
                    err_z * 100.0, surface_arrival_z_tolerance_m_ * 100.0);
                (void)moveToJointTarget(arm, ch.q_lift, "surface back up (arrival)");
                publishStage(goal_handle, "surface_recover_pegar_obj");
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                if (!planAndExecute(arm, "surface recover pegar_obj")) {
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

    // =====================================================================
    // EMPILHAR (2026-08-24): soltar o objeto carregado em cima do objeto da
    // tag `base_frame`, ja apoiado na mesa da estacao.
    //
    // Convencao que fecha a conta (dados reais, ver memoria): o pick leva o
    // TCP ao plano da tag (face de cima do cubo) e o place solta com o TCP na
    // cota em que a tag de um cubo apoiado ficaria. Logo a cota da pilha e'
    // simplesmente "onde a tag do cubo de cima vai ficar":
    //   TCP = (x_base, y_base, z_base + stack_place_z_offset), ferramenta para
    //   baixo, dedos no yaw da tag base. Pre-pose stack_pre_lift_m acima,
    //   descida vertical (mesma inclinacao nas duas), subida apos soltar.
    // =====================================================================
    // kUnreachable (2026-08-28, fila de alcance): alvo VISTO e nenhum
    // candidato x inclinacao teve IK ANTES de qualquer movimento em direcao
    // ao alvo (os alvos ficam em last_unreachable_targets_). Falha de
    // CHEGADA (FK fora da tolerancia) continua kNoIk.
    enum class StackOutcome { kOk, kBaseNotSeen, kNoIk, kMoveFailed, kUnreachable };

    /// Escada de inclinacao da ferramenta em rad: 0 e depois cada valor
    /// (graus) de `ladder_deg` em (0, 90). E a MESMA lista que a busca de
    /// deslocamento da base (reach_shift) testa — o que resolve la resolve
    /// aqui (2026-08-28).
    static std::vector<double> tiltLadderRad(const std::vector<double> & ladder_deg)
    {
        std::vector<double> tilts{0.0};
        for (const double t : ladder_deg) {
            if (t > 0.0 && t < 90.0) {
                tilts.push_back(t * M_PI / 180.0);
            }
        }
        return tilts;
    }

    /// Le a base da pilha pela MEDIANA e, se nao juntar leituras suficientes
    /// (ou a dispersao reprovar), cai para UMA leitura — degradado, mas ainda
    /// respeitando idade e `not_before`, para nunca voltar a usar a medida
    /// tirada de longe. `stack_tag_samples` <= 1 desliga a mediana.
    bool stackReadBase(
        const std::string & base_frame,
        geometry_msgs::msg::TransformStamped & out_tf,
        const std::optional<rclcpp::Time> & not_before,
        const std::string & cycle_name,
        const std::chrono::milliseconds timeout = std::chrono::milliseconds(5000))
    {
        if (stack_tag_samples_ > 1) {
            if (sampleTagTransformMedian(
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
        return sampleTagTransformMedian(
            ik_reference_frame_, base_frame, out_tf, timeout,
            std::chrono::milliseconds(0), not_before, 1, 0.0, cycle_name + " (1 leitura)");
    }

    StackOutcome placeStackedOnFrame(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base_frame,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const manip_task_execution::StackTargetKind kind =
            manip_task_execution::StackTargetKind::kCube,
        const std::string & ws = "")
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
            speak("~Empilhando pela leitura de antes");
            RCLCPP_INFO(
                get_logger(), "[STACK] usando a leitura de garra vazia de %s (sem reler com o bloco).",
                base_frame.c_str());
        } else {
            publishStage(goal_handle, "stack_detecting_base");
            speak(
                isReferenceKind(kind) ? "Procurando a marca da pilha" :
                "Procurando o bloco de baixo " + spokenTargetName(base_frame));
            waitForCameraStream("PLACE");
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
                speak("Nao vi o bloco de baixo, vou empilhar pela memoria");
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
            if (!planAndExecute(arm, "stack go tag_lateral")) {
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
        double base_yaw = from_memory ? finger_yaw_now.value_or(0.0) : frameYaw(base_tf);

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
            for (const double tilt : tiltLadderRad(stack_tilt_ladder_deg_)) {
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
                if (!moveToJointTarget(arm, q_pre, "stack pre tcp2 " + base_frame)) {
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
                    // Sem leitura nova: segue com a ULTIMA MEDIDA BOA em vez de
                    // abortar (2026-09-16).
                    //
                    // Abortar aqui derrubava o empilhamento inteiro para o
                    // fallback da mesa, e este e' justamente o pior momento para
                    // exigir uma leitura: a garra esta a ~13 cm da base COM O
                    // CUBO CARREGADO, que entra na frente da camera do punho. A
                    // re-deteccao do TCP2 ja tratava isso ("sigo com a ultima
                    // vista"); a escada nao tratava.
                    //
                    // REGRA: tentar reler e' uma MELHORIA oportunista. Falhar em
                    // reler nunca pode deixar o resultado PIOR que o
                    // comportamento antigo, que nem tentava.
                    RCLCPP_WARN(
                        get_logger(),
                        "[STACK] %s: sem leitura nova de %s — sigo com a ultima medida boa "
                        "[%.3f %.3f %.3f].",
                        label.c_str(), base_frame.c_str(), target.x(), target.y(), target.z());
                    target_out = target;
                    yaw_out = base_yaw;
                }
                for (const double tilt : tiltLadderRad(stack_tilt_ladder_deg_)) {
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
                if (!moveToJointTarget(arm, so_j1, "stack aim j1 " + base_frame)) {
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
        speak("~Levando o bloco para cima da pilha");
        // Todas as juntas juntas (pedido do operador 2026-08-24) — sem o
        // "j2 por ultimo" dos slots.
        if (!moveToJointTarget(arm, q_lift, "stack pre-pose above " + base_frame)) {
            return StackOutcome::kMoveFailed;
        }
        stack_lift_q_ = q_lift;  // subida apos soltar

        publishStage(goal_handle, "stack_final_approach");
        if (!moveToJointTarget(arm, q_final, "stack descend onto " + base_frame)) {
            return StackOutcome::kMoveFailed;
        }

        // Conferencia de chegada DESLIGADA por padrao (2026-09-16, pedido do
        // operador — e ela estava errada por construcao).
        //
        // O QUE ACONTECIA: o robo descia, encostava um cubo no outro e ENTAO
        // dizia que nao tinha conseguido empilhar. Quando o cubo toca o de
        // baixo o braco PARA — nao alcanca as juntas comandadas — e o erro de
        // FK sobe. O check lia esse erro como "nao cheguei" e recusava soltar,
        // subia de volta e caia no fallback da mesa. Ou seja: reprovava
        // exatamente o sinal de SUCESSO, o contato.
        //
        // E, mesmo sem o contato, ele nunca teve como validar a pilha: o
        // tcpErrorByFk compara as juntas COMANDADAS com as EXECUTADAS, isto e',
        // mede o rastreamento do braco — nao onde o cubo esta. Apertar essa
        // tolerancia (0.03 -> 0.01 em 14/09) nao melhorava a precisao da pilha,
        // so aumentava a chance de desistir de uma pilha que ia dar certo.
        //
        // O numero continua no log, como informacao. stack_arrival_tolerance_m
        // maior que 0 religa a recusa. Comparado ao alvo COMANDADO (com a
        // compensacao de inclinacao, quando ha').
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
            (void)moveToJointTarget(arm, q_lift, "stack back up (arrival)");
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
    bool preObserveStackBase(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & base_frame,
        const manip_task_execution::StackTargetKind kind,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const bool pp_slot = false)
    {
        using manip_task_execution::StackTargetKind;
        stack_preseen_base_.reset();
        pp_slot_ocupado_.clear();
        publishStage(goal_handle, "stack_pre_observe");
        speak(
            pp_slot ? "Olhando o encaixe " + spokenTargetName(base_frame) + " antes de pegar o bloco" :
            isReferenceKind(kind) ? "Olhando a marca da pilha antes de pegar o bloco" :
            "Olhando o bloco de baixo " + spokenTargetName(base_frame) + " antes de pegar o bloco");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (!planAndExecute(arm, "go pegar_obj (olhar a base da pilha)")) {
            RCLCPP_WARN(
                get_logger(),
                "[STACK] nao cheguei a pegar_obj para olhar a base — leio depois de pegar o bloco.");
            return !cancellationRequested();
        }
        waitForCameraStream("PLACE");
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
            speak("~Vou me alinhar com o encaixe");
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
            if (planAndExecute(arm, "stack pre_observe tag_lateral")) {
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
                pp_tag_ate_o_furo_m_ * ppEixoParaFora(framePosition(tf), frameYaw(tf))) :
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
                    framePosition(tf) + Eigen::Vector3d(0.0, 0.0, stackTcpZOffset(kind)) - recuo_furo;
                manip_task_execution::ArmModel tcp2_model{};
                tcp2_model.tcp_z = stack_pre_ik_tcp2_z_;
                bool lida = false;       // leitura fresca nesta olhada
                bool convergiu = false;  // concorda com a leitura que mirou esta olhada
                std::array<double, 5> q_pre{};
                bool pre_ok = false;
                double tilt_pre = 0.0;
                for (const double tilt : tiltLadderRad(stack_tilt_ladder_deg_)) {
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
                        ppYawCameraParaFrente(ppEixoParaFora(framePosition(tf), frameYaw(tf))),
                        2.0 * M_PI) :
                        wristForCubeYaw(frameYaw(tf), q_pre[0], tilt_pre, currentFingerYaw(arm));
                    publishStage(goal_handle, "stack_pre_observe_tcp2");
                    moved = true;
                    if (!moveToJointTarget(arm, q_pre, "stack pre_observe tcp2 " + base_frame)) {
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
                            const Eigen::Vector3d d = framePosition(fresh) - framePosition(tf);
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
            speak("~Achei a pilha, vou pegar o bloco");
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
            const bool back_ok = namedPoseJoints(arm, "pegar_obj", q_rest) ?
                moveToJointTargetJoints23First(arm, q_rest, "return pegar_obj after pre_observe") :
                [&]() {
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    return planAndExecute(arm, "return pegar_obj after pre_observe");
                }();
            if (!back_ok) {
                RCLCPP_WARN(
                    get_logger(), "[STACK] nao voltei a pegar_obj apos olhar a base — sigo para o container.");
            }
        }
        return !cancellationRequested();
    }

    // =====================================================================
    // PILHA (2026-10-21, formato 2026 da competicao).
    //
    // Dois alvos possiveis em goal.stack_on, reconhecidos pelo id da tag
    // (place_precision.hpp; parametro stack_reference_tag_ids):
    //   kReference tag 200 colada no tampo da zona de empilhamento: 1o cubo
    //              da pilha - placeStackedOnFrame com z = tag + folga + cubo;
    //   kCube      tag de um cubo ja na mesa - placeStackedOnFrame de sempre
    //              (+ memoria quando a base nao e' vista, + verificacao).
    // A profundidade da RealSense nao serve a < 0,4 m: tudo e' TAG + FK.
    // =====================================================================

    /// Cota do TCP acima da tag alvo na soltura, por tipo de alvo (o TCP fica
    /// no plano da face de CIMA do cubo carregado - convencao do pick).
    double stackTcpZOffset(manip_task_execution::StackTargetKind kind) const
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
    bool isReferenceKind(manip_task_execution::StackTargetKind kind) const
    {
        return kind == manip_task_execution::StackTargetKind::kReference;
    }

    // =====================================================================
    // MESA DE PRECISAO, refeita do zero (2026-11-16, branch mudanca_pp, pedido
    // do operador): "verificar o furo e o seu centro" e, em vez de ir direto
    // ao ponto, "ir aproximando aos poucos e recalculando esse ponto"; "a
    // descida tem que ser pensada em colocar a tag (o cubo) em cima do furo";
    // "assim que a camera nao detectar mais o furo, descer reto em z".
    //
    // Quem mede e' o pp_furo_node (manip_bringup), dentro da propria imagem:
    // centro do furo pela tag do slot e pe' do fundo do cubo no tampo. Aqui so'
    // se move o braco. Fatos de 16/11 que moldam o fluxo:
    //   - a camera olha para ALEM do cubo: com o cubo em cima do furo ela nao
    //     ve o furo em altura nenhuma; ve inteiro com o cubo >= 5,5 cm antes.
    //     Por isso a chegada e' por tras/por cima, e a ultima conferencia usa a
    //     tag do slot (que continua a' vista) + o vetor tag->furo medido antes;
    //   - punho com yaw(dedos) = yaw(tag): e' a orientacao em que a camera fica
    //     virada para a frente (a 180 graus disso ela nao ve tag nem furo);
    //   - o alvo novo sai do TCP COMANDADO + erro medido (o braco cede com o
    //     cubo: "medido + passo" desce em catraca);
    //   - poucas paradas de centimetros, nada de passinhos: a j1 perde ~1 grau
    //     ao inverter e cada trajetoria nova da' um tranco.
    // =====================================================================

    bool isPpSlot(const std::string & frame) const
    {
        const std::optional<int> id = manip_task_execution::tagIdFromFrame(frame);
        return id && std::find(
            pp_slot_tag_ids_.begin(), pp_slot_tag_ids_.end(),
            static_cast<int64_t>(*id)) != pp_slot_tag_ids_.end();
    }

    /// Direcao no tampo, a partir da tag do slot, para LONGE do robo: o eixo
    /// da tag (multiplo de 90 graus) mais alinhado com o raio do braco. O furo
    /// fica do outro lado (entre o robo e a tag).
    static Eigen::Vector3d ppEixoParaFora(const Eigen::Vector3d & tag_p, double tag_yaw)
    {
        const double raio = std::atan2(tag_p.y(), tag_p.x());
        const double a = tag_yaw + std::round((raio - tag_yaw) / (M_PI / 2.0)) * (M_PI / 2.0);
        return Eigen::Vector3d(std::cos(a), std::sin(a), 0.0);
    }

    /// Yaw dos dedos que deixa a camera olhando para alem do cubo (para o furo e a tag).
    static double ppYawCameraParaFrente(const Eigen::Vector3d & fora)
    {
        return std::atan2(fora.y(), fora.x()) - M_PI / 2.0;
    }

    struct PpMedida
    {
        bool ok{false};
        bool furo_visto{false};   ///< furo inteiro na imagem (senao: pela tag + vetor guardado)
        double lat{0.0};          ///< m, + = j1 crescendo
        double rad{0.0};          ///< m, + = para longe da base
        double giro{0.0};         ///< rad, quanto a garra tem de girar
        double alt{0.0};          ///< m, fundo do cubo acima do tampo
        std::string texto;
    };

    static double ppCampo(const std::string & msg, const std::string & chave, double padrao)
    {
        const auto pos = msg.find(chave + "=");
        if (pos == std::string::npos) {
            return padrao;
        }
        try {
            return std::stod(msg.substr(pos + chave.size() + 1));
        } catch (const std::exception &) {
            return padrao;
        }
    }

    /// Pede uma medida ao pp_furo_node. Chamar com o braco PARADO.
    PpMedida ppMedir(const std::string & slot_frame)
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
        m.lat = ppCampo(res->message, "lat_mm", 0.0) / 1000.0;
        m.rad = ppCampo(res->message, "rad_mm", 0.0) / 1000.0;
        m.giro = ppCampo(res->message, "giro_graus", 0.0) * M_PI / 180.0;
        m.alt = ppCampo(res->message, "alt_mm", 0.0) / 1000.0;
        // Medida absurda (tag trocada, reflexo): vale como "nao mediu".
        m.ok = std::abs(m.lat) < 0.12 && std::abs(m.rad) < 0.12 && std::abs(m.giro) < 0.5 &&
            m.alt > 0.0 && m.alt < 0.15;
        return m;
    }

    StackOutcome placeOnPpSlot(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & slot_frame,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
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
            speak("Procurando o encaixe " + spokenTargetName(slot_frame));
            waitForCameraStream("PLACE");
            if (!stackReadBase(slot_frame, tf, std::nullopt, "pp detect " + slot_frame)) {
                return StackOutcome::kBaseNotSeen;
            }
        }
        const Eigen::Vector3d tag_p = framePosition(tf);
        if (tag_p.y() < 0.10) {
            RCLCPP_WARN(
                get_logger(), "[PP] %s em y=%.3f (atras/sob o braco) - nao solto.",
                slot_frame.c_str(), tag_p.y());
            return StackOutcome::kBaseNotSeen;
        }
        const double tag_yaw = frameYaw(tf);
        const Eigen::Vector3d fora = ppEixoParaFora(tag_p, tag_yaw);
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
        double yaw_garra = ppYawCameraParaFrente(fora);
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
                if (!moveToJointTarget(arm, qn, etapa + " " + slot_frame)) {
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

        speak("~Chegando no encaixe " + spokenTargetName(slot_frame));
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
            speak("Nao vi o encaixe, vou descer pelo que tenho");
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
        if (!moveToJointTarget(arm, q_final, "pp descend " + slot_frame)) {
            return StackOutcome::kMoveFailed;
        }
        last_slot_decision_ = SlotDecision{"pp:" + slot_frame, table_pose, tcp_final, 0.0, std::nullopt};
        if (q_olhar) {
            pp_ajuste_ = PpAjuste{slot_frame, *q_olhar, tcp_final.z(), tag_p, fora};
        }
        return StackOutcome::kOk;
    }

    /// Dedos (manip_joint6 = esquerdo, manip_joint7 = direito) para estas posicoes.
    bool ppMoverDedos(
        const std::shared_ptr<MoveGroupInterface> & gripper, double j6, double j7,
        const std::string & label)
    {
        gripper->setStartStateToCurrentState();
        gripper->setJointValueTarget(
            std::map<std::string, double>{{"manip_joint6", j6}, {"manip_joint7", j7}});
        return planAndExecute(gripper, label);
    }

    // =====================================================================
    // AJUSTE DO CUBO DEPOIS DE SOLTAR NA PP (2026-11-26, pedido do operador):
    // "nao tem problema o robo mexer na tag uma vez que ela foi posta [...]
    // identificar onde a tag foi colocada e depois com a garra fazer um leve
    // ajuste. Caso a tag estiver mais perto da tag de referencia, [...] fecha
    // primeiro a garra da esquerda, e depois a garra da direita, a da esquerda
    // pode fechar mais que a da direita e depois abrir a garra novamente para
    // evitar pegar a tag novamente. Caso esteja mais longe, o caso oposto."
    //
    // Como ficou:
    //   1) volta a' 1a parada do place (de la' a camera ve o furo inteiro) e le
    //      a tag do CUBO e a do SLOT na mesma imagem (o erro sai relativo, sem
    //      depender da calibracao camera-braco);
    //   2) furo = tag do slot + pp_ajuste_tag_ate_o_furo_m na direcao do robo;
    //      erro = cubo - furo nessa direcao (+ = mais perto da tag do slot);
    //   3) dentro de pp_ajuste_tolerancia_m: nada a fazer;
    //   4) fora: punho girado 90 graus em relacao ao place (linha dos dedos ao
    //      longo de tag<->furo; no place ela fica de lado, ao longo da fileira,
    //      e ali os dedos so' empurrariam para os vizinhos), garra TODA aberta,
    //      desce com o TCP sobre o furo na altura da soltura;
    //   5) o dedo do lado para onde o cubo escapou fecha ate' pp_ajuste_dedo_empurra
    //      (empurra o cubo para o furo), o outro fecha so' ate' pp_ajuste_dedo_apoio
    //      (fecha menos: nao prende o cubo), abre em gripper_open e sobe.
    //      QUAL dedo esta' de qual lado sai do TF dos dedos depois de girar o
    //      punho (nao do nome "esquerda/direita"), entao vale com o punho em
    //      qualquer um dos dois giros;
    //   6) olha de novo (verificacao final) e empurra o OUTRO eixo se estiver fora;
    //      cada eixo no maximo 1 vez; depois do ultimo empurrao nao olha de novo.
    // 2026-11-26: o erro de LADO (ao longo da fileira) tambem e' corrigido, com o
    // punho do place e a garra so' ate' pp_ajuste_dedo_aberto_lado (nao abre toda:
    // bate nos vizinhos). Cada volta empurra no eixo de maior erro.
    // =====================================================================
    void ppAjustarCubo(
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
            if (!moveToJointTarget(arm, ctx.q_olhar, "pp ajuste olhar " + ctx.slot_frame)) {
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
            const Eigen::Vector3d t = viu_slot ? framePosition(tf_slot) : ctx.tag_p;
            const Eigen::Vector3d fora = viu_slot ? ppEixoParaFora(t, frameYaw(tf_slot)) : ctx.fora;   // robo -> tag
            const Eigen::Vector3d lado(-fora.y(), fora.x(), 0.0);
            const Eigen::Vector3d furo = t - tag_ate_furo * fora;
            if (!viu_cubo && viu_slot) {
                RCLCPP_WARN(
                    get_logger(), "[PP-AJUSTE] vi %s mas nao a tag do cubo %s - sem ajuste.",
                    ctx.slot_frame.c_str(), cube_frame.c_str());
                return;
            }
            // 2) Erro do cubo em relacao ao furo.
            const Eigen::Vector3d c = viu_cubo ? framePosition(tf_cubo) : t;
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
                if (empurroes > 0) {
                    speak("~Bloco ajustado no encaixe");
                }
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
            speak("~O bloco ficou fora do encaixe, vou ajustar");
            publishStage(goal_handle, "pp_ajuste_abrindo");
            if (!ppMoverDedos(gripper, aberto, aberto, "pp ajuste abrir")) {
                RCLCPP_WARN(get_logger(), "[PP-AJUSTE] a garra nao abriu - sem ajuste.");
                return;
            }
            publishStage(goal_handle, "pp_ajuste_descendo");
            if (!moveToJointTarget(arm, q_pre, "pp ajuste pre " + ctx.slot_frame) ||
                !moveToJointTarget(arm, q_baixo, "pp ajuste desce " + ctx.slot_frame))
            {
                RCLCPP_WARN(get_logger(), "[PP-AJUSTE] nao desci sobre o furo - sem ajuste.");
                (void)moveToJointTarget(arm, q_pre, "pp ajuste sobe (falha)");
                // Toda aberta os dedos esbarram nos vizinhos ao recolher.
                gripper->setStartStateToCurrentState();
                gripper->setNamedTarget("gripper_open");
                (void)planAndExecute(gripper, "pp ajuste reabrir normal");
                return;
            }
            // 5) Qual dedo esta' do lado +eixo: pelo TF dos dedos (frame do IK).
            bool esquerdo_lado_mais = false;
            try {
                const auto pl = tf_buffer_->lookupTransform(
                    ik_reference_frame_, "finger_left", tf2::TimePointZero, tf2::durationFromSec(0.5));
                const auto pr = tf_buffer_->lookupTransform(
                    ik_reference_frame_, "finger_right", tf2::TimePointZero, tf2::durationFromSec(0.5));
                esquerdo_lado_mais = (framePosition(pl) - framePosition(pr)).dot(eixo) > 0.0;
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
            if (!planAndExecute(gripper, "pp ajuste abrir")) {
                RCLCPP_WARN(get_logger(), "[PP-AJUSTE] a garra nao reabriu - subindo assim mesmo.");
            }
            if (cancellationRequested()) {
                return;
            }
            if (!moveToJointTarget(arm, q_pre, "pp ajuste sobe " + ctx.slot_frame)) {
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

    /// Yaw atual da LINHA DOS DEDOS (eixo X do TCP projetado no plano XY da
    /// base do braco), pela FK das juntas atuais. nullopt sem estado.
    std::optional<double> currentFingerYaw(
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
    double wristForCubeYaw(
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

    static double frameYaw(const geometry_msgs::msg::TransformStamped & tf)
    {
        return manip_task_execution::projectedFrameYaw(
            Eigen::Quaterniond(
                tf.transform.rotation.w, tf.transform.rotation.x,
                tf.transform.rotation.y, tf.transform.rotation.z).toRotationMatrix());
    }

    static Eigen::Vector3d framePosition(const geometry_msgs::msg::TransformStamped & tf)
    {
        return Eigen::Vector3d(
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    }

    std::chrono::milliseconds verifyTimeout() const
    {
        return std::chrono::milliseconds(std::max(300, precision_verify_timeout_ms_));
    }

    /// Procura a tag de tag_direita/tag_esquerda quando nao foi vista de
    /// pegar_obj (mesma varredura do container por cor). `moved` vira true
    /// assim que o braco sai de pegar_obj. false tambem em cancelamento.
    bool searchTagLateral(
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
            if (!planAndExecute(arm, stage_prefix + " search " + pose)) {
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
    std::vector<manip_task_execution::StackMemoryEntry> stackMemoryEntries(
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
    int stackLevelForFrame(const std::string & ws, const std::string & base_frame) const
    {
        return manip_task_execution::stackLevelFromMemory(stackMemoryEntries(ws), base_frame);
    }

    /// Base da pilha pela MEMORIA (2026-10-21): ultimo registro 'stack:' da WS
    /// cujo tag_frame == base_frame (o cubo que nos mesmos pusemos la). O z
    /// gravado e' o TOPO desse cubo = onde a tag dele esta. Sem yaw na
    /// memoria: rotacao identidade (quem chama mantem o punho).
    bool stackBaseFromMemory(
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

    /// Escada da SOLTURA (rodada 2): para cada inclinacao t da escada resolve
    /// o alvo (+ compensacao de inclinacao em z, tiltDropZCompensation, se
    /// `comp_w` > 0) e a pre-pose `pre_lift` acima. Com `mixed_pre_tilt`,
    /// quando a pre-pose nao resolve na MESMA inclinacao, aceita a pre-pose
    /// numa inclinacao MAIOR da escada: no slot a descida final vertical vale
    /// mais que a pre-pose vertical (a 0,36 m a pre-pose a 0 graus so'
    /// resolve com lift <= 2 cm). Sai o alvo comandado (compensado) e as
    /// duas inclinacoes.
    static bool solveDropLadder(
        const Eigen::Vector3d & target,
        double pre_lift,
        const std::vector<double> & ladder_deg,
        double comp_w,
        double comp_h,
        bool mixed_pre_tilt,
        std::array<double, 5> & q_final,
        std::array<double, 5> & q_lift,
        double & tilt_final,
        double & tilt_pre,
        Eigen::Vector3d & target_cmd)
    {
        const std::vector<double> tilts = tiltLadderRad(ladder_deg);
        for (std::size_t i = 0; i < tilts.size(); ++i) {
            const double t = tilts[i];
            const double dz = comp_w > 0.0 ?
                manip_task_execution::tiltDropZCompensation(t, comp_w, comp_h) : 0.0;
            const Eigen::Vector3d cmd = target + Eigen::Vector3d(0.0, 0.0, dz);
            if (!manip_task_execution::solveIk(cmd, t, 0.0, q_final)) {
                continue;
            }
            const Eigen::Vector3d lift = cmd + Eigen::Vector3d(0.0, 0.0, pre_lift);
            const std::size_t j_end = mixed_pre_tilt ? tilts.size() : i + 1;
            for (std::size_t j = i; j < j_end; ++j) {
                if (manip_task_execution::solveIk(lift, tilts[j], 0.0, q_lift)) {
                    tilt_final = t;
                    tilt_pre = tilts[j];
                    target_cmd = cmd;
                    return true;
                }
            }
        }
        return false;
    }

    /// Resolve a escada de inclinacao para um ponto do TCP E a pre-pose
    /// `pre_lift` acima dele (mesma inclinacao nas duas).
    static bool solveLadderWithLift(
        const Eigen::Vector3d & target,
        double pre_lift,
        const std::vector<double> & ladder_deg,
        std::array<double, 5> & q_final,
        std::array<double, 5> & q_lift,
        double & tilt_out)
    {
        const Eigen::Vector3d lift = target + Eigen::Vector3d(0.0, 0.0, pre_lift);
        for (const double tilt : tiltLadderRad(ladder_deg)) {
            if (manip_task_execution::solveIk(target, tilt, 0.0, q_final) &&
                manip_task_execution::solveIk(lift, tilt, 0.0, q_lift))
            {
                tilt_out = tilt;
                return true;
            }
        }
        return false;
    }

    /// O que a camera viu do cubo depois de soltar.
    struct CubeObservation
    {
        bool seen{false};
        Eigen::Vector3d p{0.0, 0.0, 0.0};   ///< tag do cubo (face de cima), manip_base_link
        double yaw{0.0};
    };

    /// Olha o cubo SOLTO de cima (2026-10-21): IK com o frame tcp2 como
    /// ferramenta sobre `expected_top` (garra ~13 cm acima da tag - a mesma
    /// distancia em que a re-deteccao do pick/pilha ja funciona), espera o
    /// braco assentar e le a tag do cubo por MEDIANA (so leituras de depois
    /// da parada). Sem IK para essa pose, le de onde o braco esta.
    /// `extra_z` > 0 = segunda leitura de mais alto (camera mais longe dos
    /// dedos abertos).
    CubeObservation observePlacedCube(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & cube_frame,
        const Eigen::Vector3d & expected_top,
        double yaw_hint,
        const std::vector<double> & ladder_deg,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage,
        double extra_z = 0.0)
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
            for (const double tilt : tiltLadderRad(ladder_deg)) {
                if (manip_task_execution::solveIk(expected_top, tilt, 0.0, q, tcp2_model)) {
                    ok = true;
                    tilt_ok = tilt;
                    break;
                }
            }
            if (ok) {
                q[4] = manip_task_execution::computeWristForCubeYaw(yaw_hint, q[0], tilt_ok);
                if (!moveToJointTarget(arm, q, "verify pose over " + cube_frame)) {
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
        obs.p = framePosition(tf);
        obs.yaw = frameYaw(tf);
        return obs;
    }

    enum class RegraspResult { kHolding, kNotGrabbed, kMoveFailed, kMoveFailedHolding };

    /// Re-pega um cubo ja solto (2026-10-21): TCP no plano da tag dele
    /// (convencao do pick), dedos nas faces (yaw da tag), fecha e confere o
    /// esforco da garra (verify_grasp_effort). kNotGrabbed = o cubo continua
    /// na mesa, garra aberta. kMoveFailedHolding = falhou DEPOIS de fechar
    /// (o cubo pode estar na garra).
    RegraspResult regraspCube(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const Eigen::Vector3d & cube_p,
        double cube_yaw,
        const std::vector<double> & ladder_deg,
        double pre_lift,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage_prefix)
    {
        std::array<double, 5> q_final{};
        std::array<double, 5> q_lift{};
        double tilt = 0.0;
        if (!solveLadderWithLift(cube_p, pre_lift, ladder_deg, q_final, q_lift, tilt)) {
            RCLCPP_ERROR(
                get_logger(), "[%s] sem IK para re-pegar o cubo em [%.3f %.3f %.3f].",
                stage_prefix.c_str(), cube_p.x(), cube_p.y(), cube_p.z());
            return RegraspResult::kNotGrabbed;
        }
        q_final[4] = manip_task_execution::computeWristForCubeYaw(cube_yaw, q_final[0], tilt);
        q_lift[4] = q_final[4];
        publishStage(goal_handle, stage_prefix + "_regrasp");
        speak("Pegando o cubo de volta");
        if (!moveToJointTarget(arm, q_lift, stage_prefix + " regrasp pre-pose")) {
            return RegraspResult::kMoveFailed;
        }
        if (!moveToJointTarget(arm, q_final, stage_prefix + " regrasp descend")) {
            return RegraspResult::kMoveFailed;
        }
        std::optional<GripperEffortSample> baseline;
        if (verify_grasp_effort_) {
            baseline = waitForFreshGripperEffort(std::chrono::milliseconds(600));
        }
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_close");
        if (!planAndExecute(gripper, stage_prefix + " regrasp close")) {
            return RegraspResult::kMoveFailed;
        }
        if (verify_grasp_effort_) {
            if (!baseline) {
                RCLCPP_WARN(
                    get_logger(),
                    "[%s] sem telemetria de esforco na re-pega - assumindo que peguei.",
                    stage_prefix.c_str());
            } else if (!verifyGraspByEffort(*baseline, stage_prefix + "-REGRASP")) {
                RCLCPP_WARN(
                    get_logger(), "[%s] a garra fechou sem o cubo - reabrindo.", stage_prefix.c_str());
                speak("!Nao consegui pegar o cubo de volta");
                gripper->setStartStateToCurrentState();
                gripper->setNamedTarget("gripper_open");
                (void)planAndExecute(gripper, stage_prefix + " regrasp reopen");
                (void)moveToJointTarget(arm, q_lift, stage_prefix + " regrasp lift (vazio)");
                return RegraspResult::kNotGrabbed;
            }
        }
        if (!moveToJointTarget(arm, q_lift, stage_prefix + " regrasp lift")) {
            return RegraspResult::kMoveFailedHolding;
        }
        return RegraspResult::kHolding;
    }

    enum class DropResult { kDone, kNoIk, kMoveFailed, kGripperFailed, kLiftFailed };

    /// Solta o cubo carregado com o TCP em `target` e os dedos no yaw da tag
    /// alvo (2026-10-21): pre-pose `pre_lift` acima, descida vertical, abre a
    /// garra, sobe de volta. Marca cube_left_on_table_ (ate' alguem re-pegar/aceitar).
    /// kLiftFailed = soltou mas nao subiu. `fk_err_xy` = erro XY do TCP por
    /// FK na soltura (< 0 sem estado); `fk_actual` = onde a ponta parou.
    /// `tilt_comp` soma a compensacao de inclinacao em z (quina baixa do cubo
    /// mantem a folga nominal); `mixed_pre_tilt` deixa a pre-pose numa
    /// inclinacao maior que a descida final (ver solveDropLadder).
    DropResult dropCubeAt(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const Eigen::Vector3d & target,
        double finger_yaw,
        const std::optional<double> & finger_yaw_now,
        const std::vector<double> & ladder_deg,
        double pre_lift,
        bool tilt_comp,
        bool mixed_pre_tilt,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::string & stage,
        double * fk_err_xy,
        Eigen::Vector3d * fk_actual,
        double * tilt_used)
    {
        std::array<double, 5> q_final{};
        std::array<double, 5> q_lift{};
        double tilt = 0.0;
        double tilt_pre = 0.0;
        Eigen::Vector3d cmd = target;
        if (!solveDropLadder(
                target, pre_lift, ladder_deg, tilt_comp ? cube_height_m_ : 0.0, cube_height_m_,
                mixed_pre_tilt, q_final, q_lift, tilt, tilt_pre, cmd))
        {
            return DropResult::kNoIk;
        }
        q_final[4] = wristForCubeYaw(finger_yaw, q_final[0], tilt, finger_yaw_now);
        q_lift[4] = wristForCubeYaw(finger_yaw, q_lift[0], tilt_pre, finger_yaw_now);
        if (tilt_used) {
            *tilt_used = tilt;
        }
        RCLCPP_INFO(
            get_logger(),
            "[%s] soltar em [%.3f %.3f %.3f] (compensacao de inclinacao %+.1f mm) dedos "
            "yaw=%.3f, final a %.0f graus, pre-pose a %.0f graus -> pre j "
            "[%.3f %.3f %.3f %.3f %.3f], final j [%.3f %.3f %.3f %.3f %.3f]",
            stage.c_str(), cmd.x(), cmd.y(), cmd.z(), (cmd.z() - target.z()) * 1000.0,
            finger_yaw, tilt * 180.0 / M_PI, tilt_pre * 180.0 / M_PI,
            q_lift[0], q_lift[1], q_lift[2], q_lift[3], q_lift[4],
            q_final[0], q_final[1], q_final[2], q_final[3], q_final[4]);
        publishStage(goal_handle, stage);
        stack_arm_moved_ = true;
        if (!moveToJointTarget(arm, q_lift, stage + " pre-pose")) {
            return DropResult::kMoveFailed;
        }
        if (!moveToJointTarget(arm, q_final, stage + " descend")) {
            return DropResult::kMoveFailed;
        }
        Eigen::Vector3d actual = cmd;
        const double err3d = tcpErrorByFk(arm, cmd, &actual);
        if (fk_actual) {
            *fk_actual = actual;
        }
        if (fk_err_xy) {
            *fk_err_xy = err3d < 0.0 ? -1.0 : std::hypot(actual.x() - cmd.x(), actual.y() - cmd.y());
        }
        if (err3d >= 0.0) {
            RCLCPP_INFO(
                get_logger(), "[%s] FK na soltura: erro 3D %.1f mm, XY %.1f mm (informativo).",
                stage.c_str(), err3d * 1000.0,
                std::hypot(actual.x() - cmd.x(), actual.y() - cmd.y()) * 1000.0);
        }
        gripper->setStartStateToCurrentState();
        // 2026-11-17 (pedido do operador): na ENTREGA nunca gripper_full_open,
        // so' gripper_open (os dedos largos esbarram nos vizinhos).
        gripper->setNamedTarget("gripper_open");
        if (!planAndExecute(gripper, stage + " open gripper")) {
            return DropResult::kGripperFailed;
        }
        cube_left_on_table_ = true;
        if (!sleepInterruptibly(std::chrono::milliseconds(std::max(0, stack_settle_ms_) / 2))) {
            return DropResult::kLiftFailed;
        }
        if (!moveToJointTarget(arm, q_lift, stage + " lift after release")) {
            return DropResult::kLiftFailed;
        }
        return DropResult::kDone;
    }

    // =====================================================================
    // VERIFICACAO APOS SOLTAR NA PILHA / TAG DE REFERENCIA (2026-10-21).
    // Chamada pelo runPlaceCycle depois de abrir a garra e subir: olha a tag
    // do cubo solto de cima (observePlacedCube); (x, y) deve bater com a base
    // e z com base + cubo (stack_verify_*_tolerance_m). Fora: re-pega
    // (regraspCube), corrige pelo erro medido e solta UMA vez mais. Em
    // qualquer caso a memoria de slots e' regravada com a posicao VISTA do
    // topo (cadeia 'stack:' usada pela memoria da pilha e pelo nivel).
    // Melhor esforco: so' reprova a entrega se o cubo puder ter ficado na
    // garra (devolve false -> falha_com_bloco_na_garra).
    // =====================================================================
    bool verifyAndCorrectStackedCube(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & cube_frame,
        const std::string & ws,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        using manip_task_execution::PlacementDecision;
        const PostReleaseCheck chk = *post_release_check_;
        const std::string tag = isReferenceKind(chk.kind) ? "REF" : "STACK";
        const std::optional<double> finger_yaw_now = currentFingerYaw(arm);

        CubeObservation obs = observePlacedCube(
            arm, cube_frame, chk.expected_top, chk.yaw, stack_tilt_ladder_deg_, goal_handle,
            "stack_verifying");
        if (cancellationRequested()) {
            return true;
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
        // O cubo visto esta SOBRE a base? Falso = caiu/tombou: a memoria
        // guarda a posicao como obstaculo ('stack_caiu:'), nao como pilha.
        bool on_pile = true;
        const auto off_pile = [&](double z) {
                return z < chk.expected_top.z() - cube_height_m_ / 2.0;
            };
        if (decision == PlacementDecision::kAcceptUnverified) {
            RCLCPP_WARN(
                get_logger(), "[%s] pilha nao verificada (tag do cubo nao vista) - memoria com o z esperado.",
                tag.c_str());
        }
        if (decision == PlacementDecision::kRetry && !stack_verify_correct_) {
            // 2026-11-03: sem re-pega (ver stack_verify_correct). O z lido
            // nao e' confiavel, entao a memoria fica com o z esperado.
            RCLCPP_WARN(
                get_logger(),
                "[%s] leitura fora da tolerancia (dxy=%.1f mm, dz=%+.1f mm), mas nao mexo na pilha "
                "(stack_verify_correct=false).",
                tag.c_str(), po.err_xy_m * 1000.0, po.err_z_m * 1000.0);
            cube_p = Eigen::Vector3d(obs.p.x(), obs.p.y(), chk.expected_top.z());
        } else if (decision == PlacementDecision::kRetry) {
            // Rodada 2: a re-pega tem PISO (topo esperado - cubo - tol: o cubo
            // pode no maximo ter caido um nivel) e a correcao xy so' vale com
            // o cubo SOBRE a base; tombado/caido volta ao alvo original.
            using manip_task_execution::PileFix;
            const double floor_z = manip_task_execution::pileRegraspFloorZ(
                chk.expected_top.z(), cube_height_m_, stack_verify_z_tolerance_m_);
            const PileFix fix = manip_task_execution::pileFixFor(
                obs.p.z(), chk.expected_top.z(), cube_height_m_, stack_verify_z_tolerance_m_);
            RCLCPP_INFO(
                get_logger(), "[%s] cubo visto z=%.4f (topo esperado %.4f, piso de re-pega %.4f): %s",
                tag.c_str(), obs.p.z(), chk.expected_top.z(), floor_z,
                manip_task_execution::pileFixName(fix));
            on_pile = !off_pile(obs.p.z());
            if (fix == PileFix::kLeave) {
                RCLCPP_WARN(
                    get_logger(),
                    "[%s] cubo %.1f mm abaixo do piso de re-pega - caiu da pilha; nao desco ate' la, "
                    "fica onde esta.",
                    tag.c_str(), (floor_z - obs.p.z()) * 1000.0);
                speak("!O bloco caiu da pilha, vou deixar onde esta");
            } else {
                publishStage(goal_handle, "stack_recorrect");
                speak("O bloco ficou fora do lugar, vou ajeitar");
                Eigen::Vector3d grasp_p = obs.p;
                grasp_p.z() = std::max(obs.p.z(), floor_z);
                const RegraspResult rr = regraspCube(
                    arm, gripper, grasp_p, obs.yaw, stack_tilt_ladder_deg_, stack_pre_lift_m_,
                    goal_handle, isReferenceKind(chk.kind) ? "ref" : "stack");
                if (rr == RegraspResult::kMoveFailedHolding) {
                    RCLCPP_ERROR(get_logger(), "[%s] falha apos fechar a garra na re-pega - o cubo pode estar na garra.", tag.c_str());
                    return false;
                }
                if (rr == RegraspResult::kHolding) {
                    Eigen::Vector3d target2 = chk.tcp_target;
                    if (fix == PileFix::kCorrectXy) {
                        Eigen::Vector2d err(obs.p.x() - chk.expected_top.x(), obs.p.y() - chk.expected_top.y());
                        const double n = err.norm();
                        if (n > kPileCorrectionMaxM && n > 0.0) {
                            err *= kPileCorrectionMaxM / n;
                        }
                        target2 -= Eigen::Vector3d(err.x(), err.y(), 0.0);
                        RCLCPP_INFO(
                            get_logger(), "[%s] correcao xy (%+.1f %+.1f) mm sobre o alvo original.",
                            tag.c_str(), -err.x() * 1000.0, -err.y() * 1000.0);
                    } else {
                        RCLCPP_INFO(
                            get_logger(),
                            "[%s] cubo tinha saido da base (dz=%+.1f mm): solto de novo no alvo original, "
                            "sem correcao.",
                            tag.c_str(), (obs.p.z() - chk.expected_top.z()) * 1000.0);
                    }
                    const bool comp = isReferenceKind(chk.kind);
                    double fk_err_xy = -1.0;
                    Eigen::Vector3d fk_actual = target2;
                    DropResult dr = dropCubeAt(
                        arm, gripper, target2, chk.yaw, finger_yaw_now, stack_tilt_ladder_deg_,
                        stack_pre_lift_m_, comp, false, goal_handle, "stack_recorrect_drop",
                        &fk_err_xy, &fk_actual, nullptr);
                    if (dr == DropResult::kNoIk && fix == PileFix::kCorrectXy) {
                        RCLCPP_WARN(get_logger(), "[%s] sem IK no alvo corrigido - soltando no alvo original.", tag.c_str());
                        target2 = chk.tcp_target;
                        dr = dropCubeAt(
                            arm, gripper, target2, chk.yaw, finger_yaw_now, stack_tilt_ladder_deg_,
                            stack_pre_lift_m_, comp, false, goal_handle, "stack_recorrect_drop",
                            &fk_err_xy, &fk_actual, nullptr);
                    }
                    if (dr == DropResult::kNoIk || dr == DropResult::kMoveFailed ||
                        dr == DropResult::kGripperFailed)
                    {
                        RCLCPP_ERROR(
                            get_logger(), "[%s] nao consegui soltar o cubo de novo - pode ter ficado na garra.",
                            tag.c_str());
                        cube_left_on_table_ = false;
                        return false;
                    }
                    cube_left_on_table_ = false;
                    const CubeObservation obs2 = observePlacedCube(
                        arm, cube_frame, chk.expected_top, chk.yaw, stack_tilt_ladder_deg_, goal_handle,
                        "stack_verifying_2");
                    if (obs2.seen) {
                        cube_p = obs2.p;
                        on_pile = !off_pile(obs2.p.z());
                        const double dxy = std::hypot(
                            obs2.p.x() - chk.expected_top.x(), obs2.p.y() - chk.expected_top.y());
                        RCLCPP_INFO(
                            get_logger(), "[%s] apos a correcao: dxy=%.1f mm, dz=%+.1f mm (%s).",
                            tag.c_str(), dxy * 1000.0, (obs2.p.z() - chk.expected_top.z()) * 1000.0,
                            !on_pile ? "caiu da pilha de novo - fica" :
                            dxy <= stack_verify_xy_tolerance_m_ ? "ok" : "ainda fora, aceito com aviso");
                    } else {
                        // TCP -> centro do cubo: desfaz a correcao da escadinha.
                        cube_p = Eigen::Vector3d(
                            target2.x() + chk.expected_top.x() - chk.tcp_target.x(),
                            target2.y() + chk.expected_top.y() - chk.tcp_target.y(),
                            chk.expected_top.z());
                        on_pile = true;
                        RCLCPP_WARN(get_logger(), "[%s] cubo nao visto apos a correcao - memoria com o esperado.", tag.c_str());
                    }
                } else {
                    RCLCPP_WARN(get_logger(), "[%s] nao re-peguei o cubo - fica como esta.", tag.c_str());
                }
            }
        }

        // Memoria: topo VISTO (ou esperado) do cubo, para o proximo nivel.
        // Cubo fora da base: registro 'stack_caiu:' (obstaculo, nao conta na
        // cadeia da pilha).
        if (last_slot_decision_) {
            last_slot_decision_->cube_p = cube_p;
            if (!on_pile) {
                last_slot_decision_->slot = "stack_caiu:" + chk.base_frame;
            }
            if (slot_memory_enabled_ && !cube_frame.empty()) {
                std::size_t removed = 0;
                std::string err;
                (void)container_state_store_->removeTableSlotsForTag(cube_frame, &removed, &err);
            }
            recordSlotUsed(arm, ws, cube_frame);
        }
        return true;
    }

    // =====================================================================
    // CONTAINER POR COR (2026-08-25): soltar o objeto DENTRO do container
    // vermelho/azul que a camera ve na mesa de destino. NAO e' o pote a
    // bordo (container1..3). Fluxo espelhado em placeStackedOnFrame.
    // =====================================================================
    std::string containerFrameForColor(const std::string & color) const
    {
        if (color == "RED") {
            return container_frame_red_;
        }
        if (color == "BLUE") {
            return container_frame_blue_;
        }
        return "";
    }

    static std::string containerColorPt(const std::string & color)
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
    bool tabletopZForPose(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & table_pose,
        double * z_out) const
    {
        std::array<double, 5> q{};
        if (!namedPoseJoints(arm, table_pose, q)) {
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
    void publishContainerPlaneZ(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<const PlaceTag::Goal> & goal)
    {
        container_plane_z_.reset();
        // Publica para TODO goal em mesa comum (nao so' os com cor): o detector
        // tambem alimenta os obstaculos dos places normais e precisa do plano
        // da mesa ATUAL (o topico e' latched — sem isso ficaria com a mesa
        // anterior ou o default).
        if (isShelfPlaceTarget(goal->table_pose) || isTfPlaceTarget(goal->table_pose) ||
            normalizedWs(goal->ws).rfind("WS", 0) != 0)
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
    StackOutcome placeIntoContainer(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::string & color,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        bool dry_run = false)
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
        speak("~Procurando o container " + cor);
        waitForCameraStream("PLACE");

        const auto detect_timeout = std::chrono::milliseconds(
            static_cast<int>(std::max(0.2, container_detect_timeout_sec_) * 1000.0));
        bool seen = waitForTagTransform(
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
                if (!planAndExecute(arm, std::string("container search ") + pose)) {
                    return StackOutcome::kMoveFailed;
                }
                if (!sleepInterruptibly(std::chrono::milliseconds(800))) {
                    return StackOutcome::kMoveFailed;
                }
                if (waitForTagTransform(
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
            if (!planAndExecute(arm, "container go tag_lateral")) {
                return StackOutcome::kMoveFailed;
            }
            if (!sleepInterruptibly(std::chrono::milliseconds(1000))) {
                return StackOutcome::kMoveFailed;
            }
            if (!waitForTagTransform(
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

        const std::vector<double> tilts = tiltLadderRad(container_tilt_ladder_deg_);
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
        speak("~Levando o bloco para o container " + cor);
        container_arm_moved_ = true;
        // Pedido do operador (25/08): so' descer depois que as outras juntas
        // estao certas. 1) base e punho (j1, j4, j5) com o braco na altura
        // atual; 2) j2+j3 ate' a pose de ELEVACAO (mesmo x,y, +stack_pre_lift_m
        // acima do alvo); 3) descida vertical curta ate' o alvo.
        if (!moveToJointTargetJoints23Last(arm, q_lift, "container above " + frame)) {
            return StackOutcome::kMoveFailed;
        }
        if (!moveToJointTarget(arm, q, "container descend " + frame)) {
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
            (void)moveToJointTarget(arm, q_lift, "container back up (arrival)");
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

    /// Fila de alcance (2026-08-28): o container/pilha foi VISTO e nenhum
    /// candidato x inclinacao teve IK antes de qualquer movimento
    /// (StackOutcome::kUnreachable). Com o bailout ligado e o goal ainda nao
    /// sendo a tentativa final da estacao, o place sai cedo: pergunta a
    /// reach_shift quantos cm de lado a base precisa andar (mesma IK, mesma
    /// escada de inclinacao e mesma elevacao stack_pre_lift_m que a
    /// aproximacao usa) e marca a falha como "alvo_fora_de_alcance" — SEM
    /// fallback de mesa e SEM soltar; o chamador (runPlaceCycle) devolve o
    /// cubo ao container de bordo e execute() responde skipped/unreachable.
    /// Devolve false quando o caminho de sempre (fallback na mesa) deve
    /// seguir: tentativa final, bailout desligado ou contradicao da IK.
    bool tryUnreachableBailout(
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle,
        const std::vector<double> & tilt_ladder_deg,
        const std::string & log_tag,
        const std::string & spoken_prefix)
    {
        const bool final_attempt = goal_handle->get_goal()->final_attempt;
        if (!unreachable_bailout_enabled_ || final_attempt) {
            RCLCPP_WARN(
                get_logger(),
                "[%s] alvo VISTO fora de alcance; %s — seguindo o caminho de sempre "
                "(fallback na mesa).",
                log_tag.c_str(),
                final_attempt ? "tentativa FINAL da estacao" : "unreachable_bailout_enabled=false");
            return false;
        }
        if (last_unreachable_targets_.empty()) {
            // Nao deveria acontecer (kUnreachable sempre guarda os alvos).
            RCLCPP_WARN(
                get_logger(),
                "[%s] fora de alcance sem alvos guardados — seguindo o caminho de sempre.",
                log_tag.c_str());
            return false;
        }

        publishStage(goal_handle, "unreachable_check");
        manip_task_execution::ReachShiftOptions opts;
        opts.candidates_m = unreachable_shift_candidates_m_;
        opts.tilts_rad = tiltLadderRad(tilt_ladder_deg);
        opts.q5_fixed = 0.0;
        opts.lift_m = stack_pre_lift_m_;
        opts.undershoot_margin_m = unreachable_shift_margin_m_;
        const manip_task_execution::ReachShiftResult shift =
            manip_task_execution::findBaseShiftForReach(last_unreachable_targets_, opts);
        const Eigen::Vector3d & first = last_unreachable_targets_.front();

        if (shift.reachable_now) {
            // Contradicao: a mesma IK, com a mesma escada e a mesma elevacao,
            // resolveu um dos alvos sem mover a base. Nao adia — segue o
            // fallback de sempre.
            RCLCPP_WARN(
                get_logger(),
                "[%s] reach_shift resolve o alvo [%.3f %.3f %.3f] SEM mover a base, "
                "mas a aproximacao nao achou IK. Seguindo o caminho de sempre.",
                log_tag.c_str(), first.x(), first.y(), first.z());
            return false;
        }

        last_failure_unreachable_ = true;
        last_suggested_shift_m_ = shift.shift_m;
        last_place_failure_reason_ = "alvo_fora_de_alcance";
        RCLCPP_WARN(
            get_logger(),
            "[%s] alvo VISTO em [%.3f %.3f %.3f] (%s, %zu candidato(s)) FORA DO ALCANCE. "
            "Sugestao de deslocamento da base: %+.2f m (%s; alvo deslocado "
            "[%.3f %.3f %.3f], inclinacao %.0f graus). Saindo cedo: sem fallback de "
            "mesa, devolvendo o bloco ao container de bordo (fila de alcance).",
            log_tag.c_str(), first.x(), first.y(), first.z(),
            ik_reference_frame_.c_str(), last_unreachable_targets_.size(),
            shift.shift_m,
            shift.shift_m == 0.0 ? "de lado nao resolve" :
            (shift.shift_m > 0.0 ? "esquerda" : "direita"),
            shift.shifted_target.x(), shift.shifted_target.y(), shift.shifted_target.z(),
            shift.tilt_rad * 180.0 / M_PI);
        speak(
            spoken_prefix + " esta fora do meu alcance" +
            (shift.shift_m != 0.0 ? ", vou precisar me mover" : ""));
        return true;
    }

    bool moveToPlaceTarget(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & /*gripper*/,
        const std::string & table_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        stack_lift_q_.reset();
        pp_ajuste_.reset();
        container_exit_pending_ = false;
        stack_arm_moved_ = false;
        container_arm_moved_ = false;
        surface_arm_moved_ = false;
        post_release_check_.reset();
        {
            const auto goal = goal_handle->get_goal();
            if (!goal->stack_on.empty()) {
                // 2026-10-21: o tipo do alvo vem do id da tag (tag de
                // referencia da pilha / cubo).
                const manip_task_execution::StackTargetKind kind =
                    manip_task_execution::classifyStackTarget(
                        goal->stack_on, stack_reference_tag_ids_);
                if (isShelfPlaceTarget(table_pose)) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[STACK] empilhar na prateleira (%s) nao e suportado — place normal.",
                        table_pose.c_str());
                } else if (isPpSlot(goal->stack_on)) {
                    // Mesa de precisao (2026-11-16): chegada em paradas com a
                    // camera medindo o furo. Nunca cai na mesa comum: sem como
                    // soltar no furo, o bloco volta ao pote de bordo e o
                    // executor tenta depois (replanejamento).
                    const StackOutcome out =
                        placeOnPpSlot(arm, goal->stack_on, table_pose, goal_handle);
                    if (out == StackOutcome::kOk) {
                        return true;
                    }
                    if (out == StackOutcome::kUnreachable &&
                        tryUnreachableBailout(
                            goal_handle, std::vector<double>{}, "PP", "O encaixe"))
                    {
                        return false;
                    }
                    if (out == StackOutcome::kMoveFailed) {
                        last_place_failure_reason_ = "pp_movimento_falhou";
                        return false;
                    }
                    last_place_failure_reason_ =
                        pp_slot_ocupado_ == goal->stack_on ? "slot_ocupado" :
                        out == StackOutcome::kBaseNotSeen ? "slot_nao_visto" : "alvo_fora_de_alcance";
                    last_failure_unreachable_ = true;
                    last_suggested_shift_m_ = 0.0;
                    stack_arm_moved_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "[PP] nao soltei em %s (%s) - devolvendo o bloco ao container de bordo.",
                        goal->stack_on.c_str(), last_place_failure_reason_.c_str());
                    speak("Nao consegui chegar no encaixe, vou guardar o bloco de volta");
                    return false;
                } else {
                    if (kind == manip_task_execution::StackTargetKind::kReference) {
                        RCLCPP_INFO(
                            get_logger(),
                            "[STACK] stack_on=%s e' a tag de referencia da pilha - primeiro cubo.",
                            goal->stack_on.c_str());
                    }
                    const StackOutcome out = placeStackedOnFrame(
                        arm, goal->stack_on, table_pose, goal_handle, kind, normalizedWs(goal->ws));
                    if (out == StackOutcome::kOk) {
                        return true;
                    }
                    // Fila de alcance (2026-08-28): base VISTA, sem IK antes
                    // de mover — sai cedo, sem fallback de mesa e sem soltar.
                    if (out == StackOutcome::kUnreachable &&
                        tryUnreachableBailout(
                            goal_handle, stack_tilt_ladder_deg_, "STACK",
                            "O bloco base esta fora do meu alcance"))
                    {
                        return false;
                    }
                    // 2026-10-21 (rodada 2): a tag de referencia (kReference,
                    // tag 200) e' o MARCO da pilha - nao vista / sem alcance
                    // NAO cai na mesa comum (a pilha inteira nasceria fora do
                    // marco): o cubo volta ao container de bordo (unreachable,
                    // sugestao 0).
                    if ((out == StackOutcome::kBaseNotSeen || out == StackOutcome::kNoIk ||
                        out == StackOutcome::kUnreachable) && isReferenceKind(kind))
                    {
                        last_place_failure_reason_ =
                            out == StackOutcome::kBaseNotSeen ? "base_nao_vista" :
                            out == StackOutcome::kNoIk ? "chegada_fora_da_tolerancia" :
                            "alvo_fora_de_alcance";
                        last_failure_unreachable_ = true;
                        last_suggested_shift_m_ = 0.0;
                        // Chegada reprovada: o braco esta na pre-pose acima
                        // da marca — a devolucao passa por pegar_obj antes.
                        if (out == StackOutcome::kNoIk) {
                            stack_arm_moved_ = true;
                        }
                        RCLCPP_WARN(
                            get_logger(),
                            "[STACK] marco da pilha (%s): nao empilhei sobre %s (%s) e NAO vou soltar "
                            "na mesa — devolvendo o bloco ao container de bordo (unreachable, "
                            "sugestao 0).",
                            goal->ws.c_str(), goal->stack_on.c_str(),
                            last_place_failure_reason_.c_str());
                        speak("Nao achei a marca da pilha, vou guardar o bloco de volta");
                        return false;
                    }
                    if (out == StackOutcome::kMoveFailed || !stack_fallback_to_table_) {
                        last_place_failure_reason_ = "empilhar_falhou";
                        return false;
                    }
                    RCLCPP_WARN(
                        get_logger(),
                        "[STACK] nao consegui empilhar sobre %s (%s) — soltando na mesa "
                        "normalmente (%s).",
                        goal->stack_on.c_str(),
                        out == StackOutcome::kBaseNotSeen ? "base nao vista" : "sem IK/chegada",
                        table_pose.c_str());
                    speak("!Nao consegui empilhar, vou soltar na mesa");
                    // Volta a pegar_obj antes do caminho normal (o braco pode
                    // estar em tag_direita/esquerda ou na pre-pose).
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    if (!planAndExecute(arm, "stack fallback return pegar_obj")) {
                        last_place_failure_reason_ = "empilhar_falhou";
                        return false;
                    }
                }
            }
        }

        // Container por cor (2026-08-25): so em mesa comum WS_*, nunca junto
        // com empilhamento (o executor ja rejeita a combinacao).
        {
            const auto goal = goal_handle->get_goal();
            if (!goal->container_color.empty() && goal->stack_on.empty()) {
                const std::string cor = containerColorPt(goal->container_color);
                container_arm_moved_ = false;
                if (containerFrameForColor(goal->container_color).empty()) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] cor '%s' sem container fisico (RED|BLUE) — place normal.",
                        goal->container_color.c_str());
                } else if (isShelfPlaceTarget(table_pose) || isTfPlaceTarget(table_pose) ||
                    normalizedWs(goal->ws).rfind("WS", 0) != 0)
                {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] container por cor so em mesa comum WS_* (mesa '%s', ws '%s') "
                        "— place normal.",
                        table_pose.c_str(), goal->ws.c_str());
                } else {
                    const StackOutcome out = placeIntoContainer(
                        arm, goal->container_color, table_pose, goal_handle);
                    if (out == StackOutcome::kOk) {
                        return true;
                    }
                    // Fila de alcance (2026-08-28): container VISTO, sem IK
                    // em nenhum candidato antes de mover — sai cedo, sem
                    // fallback de mesa e sem soltar (28/08: o azul a
                    // x=+0,20 m caia na mesa em silencio).
                    if (out == StackOutcome::kUnreachable &&
                        tryUnreachableBailout(
                            goal_handle, container_tilt_ladder_deg_, "CONTAINER",
                            "O container " + cor + " esta fora do meu alcance"))
                    {
                        return false;
                    }
                    if (out == StackOutcome::kMoveFailed || !container_fallback_to_table_) {
                        last_place_failure_reason_ = "container_falhou";
                        return false;
                    }
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] nao consegui soltar no container %s (%s) — soltando na "
                        "mesa normalmente (%s).",
                        cor.c_str(),
                        out == StackOutcome::kBaseNotSeen ? "nao visto" : "sem IK/chegada",
                        table_pose.c_str());
                    speak(
                        out == StackOutcome::kBaseNotSeen
                            ? "Nao vi o container " + cor + ", vou soltar na mesa"
                            : "Nao consegui chegar no container " + cor + ", vou soltar na mesa");
                    if (container_arm_moved_) {
                        arm->setStartStateToCurrentState();
                        arm->setEndEffectorLink("tcp");
                        arm->setNamedTarget("pegar_obj");
                        if (!planAndExecute(arm, "container fallback return pegar_obj")) {
                            last_place_failure_reason_ = "container_falhou";
                            return false;
                        }
                    }
                }
            }
        }

        // Place normal na mesa (poses nomeadas do SRDF / slots MesaX.N e
        // prateleira): NAO tem conceito de alcance — as poses sao fixas em
        // juntas e sempre resolvem. A fila de alcance (2026-08-28) so vale
        // para container por cor e pilha, cujos alvos vem da camera.
        if (!isTfPlaceTarget(table_pose)) {
            if (isShelfPlaceTarget(table_pose)) {
                publishStage(goal_handle, "shelf_waypoint");
                speak("~Passando pela pose da prateleira");
                if (!goToShelfWaypoint(arm, "place shelf waypoint before " + table_pose)) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "[PLACE] nao cheguei ao waypoint %s — abortando antes "
                        "de %s para nao bater na prateleira.",
                        kShelfWaypointPose, table_pose.c_str());
                    return false;
                }
            }

            // Mesa comum de uma WS: escolha de slot por camera (2026-08-21).
            // Fora da guarda (shelf, goal sem ws, slot explicito, flag
            // off) segue byte a byte o caminho legado abaixo.
            {
                const auto goal = goal_handle->get_goal();
                std::string why;
                if (slotSelectionApplies(table_pose, goal->ws, &why)) {
                    // SUPERFICIE LIVRE (2026-10-19): camera + regras do
                    // rulebook antes das poses fixas. Qualquer saida sem
                    // entrega que nao seja falha de movimento cai nas poses
                    // fixas (byte a byte o fluxo de 2026-08-21).
                    if (surface_place_enabled_) {
                        const SurfaceOutcome out = placeWithSurfacePlanner(
                            arm, table_pose, normalizedWs(goal->ws), goal->tag_frame, goal_handle);
                        if (out == SurfaceOutcome::kOk) {
                            return true;
                        }
                        if (out == SurfaceOutcome::kMoveFailed) {
                            last_place_failure_reason_ = "superficie_falhou";
                            return false;
                        }
                        if (out == SurfaceOutcome::kUnreachable &&
                            tryUnreachableBailout(
                                goal_handle, surface_tilt_ladder_deg_, "SUPERFICIE",
                                "O lugar livre na mesa"))
                        {
                            return false;
                        }
                        if (!surface_fallback_legacy_slots_) {
                            last_place_failure_reason_ = surfaceFailReason(out);
                            return false;
                        }
                        RCLCPP_WARN(
                            get_logger(),
                            "[SUPERFICIE] sem entrega pela superficie (%s) — caindo nas poses "
                            "fixas da mesa (%s).",
                            surfaceFailReason(out).c_str(), table_pose.c_str());
                        if (out != SurfaceOutcome::kNotAvailable) {
                            speak("Vou usar as posicoes fixas da mesa");
                        }
                        if (surface_arm_moved_) {
                            publishStage(goal_handle, "surface_return_pegar_obj");
                            arm->setStartStateToCurrentState();
                            arm->setEndEffectorLink("tcp");
                            arm->setNamedTarget("pegar_obj");
                            if (!planAndExecute(arm, "surface fallback return pegar_obj")) {
                                last_place_failure_reason_ = "superficie_falhou";
                                return false;
                            }
                            surface_arm_moved_ = false;
                        }
                    }
                    return placeWithSlotSelection(
                        arm, table_pose, normalizedWs(goal->ws), goal->tag_frame, goal_handle);
                }
                if (!isShelfPlaceTarget(table_pose)) {
                    RCLCPP_INFO(
                        get_logger(), "[SLOT] pose unica legada '%s' (%s).",
                        table_pose.c_str(), why.c_str());
                }
            }

            speak("~Indo para a pose de entrega " + spokenTargetName(table_pose));
            if (!isShelfPlaceTarget(table_pose)) {
                // Mesa comum (pose unica): j2 por ultimo, como nos slots.
                std::array<double, 5> q{};
                if (namedPoseJoints(arm, table_pose, q)) {
                    return moveToJointTargetJoint2Last(arm, q, "go " + table_pose);
                }
            }
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget(table_pose);
            if (isShelfPlaceTarget(table_pose)) {
                return planAndExecuteShelfSlow(arm, "go " + table_pose);
            }
            return planAndExecute(arm, "go " + table_pose);
        }

        publishStage(goal_handle, "detecting_place_tag");
        speak("~Procurando o alvo de entrega " + spokenTargetName(table_pose));
        waitForCameraStream("PLACE");

        // 2026-08-17: TODO o fluxo TF do place roda no frame da base do
        // braco (ik_reference_frame_) — e o frame da IK custom, e o lookup
        // inicial ja era feito nele (o log antigo dizia base_footprint por
        // engano).
        geometry_msgs::msg::TransformStamped target_tf;
        if (!waitForTagTransform(
                ik_reference_frame_,
                table_pose,
                target_tf,
                std::chrono::milliseconds(5000),
                std::chrono::milliseconds(200),
                "place detect " + table_pose)) {
            speak("!Nao encontrei o alvo de entrega " + spokenTargetName(table_pose));
            return false;
        }

        publishStage(goal_handle, "place_pre_approach");
        speak("~Alvo visto, ajustando a aproximacao");

        constexpr double kTagXNearZero = 0.1;
        const double tag_x = target_tf.transform.translation.x;

        RCLCPP_INFO(
            get_logger(),
            "[PLACE] initial TF %s <- %s: x=%.4f y=%.4f z=%.4f",
            ik_reference_frame_.c_str(),
            table_pose.c_str(),
            target_tf.transform.translation.x,
            target_tf.transform.translation.y,
            target_tf.transform.translation.z);

        if (std::abs(tag_x) > kTagXNearZero) {
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");

            if (tag_x > 0.0) {
                arm->setNamedTarget("tag_direita");
                if (!planAndExecute(arm, "place go tag_direita")) {
                    return false;
                }
            } else {
                arm->setNamedTarget("tag_esquerda");
                if (!planAndExecute(arm, "place go tag_esquerda")) {
                    return false;
                }
            }
        }

        if (!sleepInterruptibly(std::chrono::milliseconds(1000))) {
            return false;
        }

        if (!waitForTagTransform(
                ik_reference_frame_,
                table_pose,
                target_tf,
                std::chrono::milliseconds(3000),
                std::chrono::milliseconds(200),
                "place final " + table_pose)) {
            speak("Perdi o alvo antes da aproximacao final");
            return false;
        }

        RCLCPP_INFO(
            get_logger(),
            "[PLACE] final TF %s <- %s: x=%.4f y=%.4f z=%.4f",
            ik_reference_frame_.c_str(),
            table_pose.c_str(),
            target_tf.transform.translation.x,
            target_tf.transform.translation.y,
            target_tf.transform.translation.z);

        // O mount do braco e translacao + yaw puro (eixos Z paralelos ao
        // base_footprint), entao o offset em Z vale identico neste frame.
        target_tf.transform.translation.z += container_place_z_offset_;

        publishStage(goal_handle, "place_final_approach");
        return approachPlaceTargetCustomIk(
            arm, target_tf, "place above " + table_pose);
    }

    rclcpp_action::GoalResponse
    handle_goal(
        const rclcpp_action::GoalUUID&,
        std::shared_ptr<const PlaceTag::Goal> goal)
    {
        if (goal->tag_frame.empty() || goal->table_pose.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "Rejecting PLACE goal: tag_frame and table_pose are required");
            return rclcpp_action::GoalResponse::REJECT;
        }

        if (!execution_lock_->tryAcquire()) {
            RCLCPP_WARN(
                get_logger(),
                "Rejecting PLACE for '%s': manipulator is busy",
                goal->tag_frame.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }

        cancel_requested_.store(false);
        RCLCPP_INFO(
            get_logger(),
            "Received place goal tag=%s table=%s ws=%s stack_on=%s container_color=%s "
            "wall_sides=%s final_attempt=%s base_shift_total=%+.3f",
            goal->tag_frame.c_str(),
            goal->table_pose.c_str(),
            goal->ws.c_str(),
            goal->stack_on.empty() ? "-" : goal->stack_on.c_str(),
            goal->container_color.empty() ? "-" : goal->container_color.c_str(),
            goal->wall_sides.empty() ? "-" : goal->wall_sides.c_str(),
            goal->final_attempt ? "true" : "false",
            base_shift_total_.load(std::memory_order_relaxed));
        if (!goal->container_color.empty() &&
            goal->container_color != "RED" && goal->container_color != "BLUE")
        {
            RCLCPP_WARN(
                get_logger(),
                "container_color '%s' desconhecida (esperado RED|BLUE) — place na mesa.",
                goal->container_color.c_str());
        }
        if (!goal->container_color.empty() && !goal->stack_on.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "container_color e stack_on juntos: empilhar tem precedencia, container ignorado.");
        }

        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse
    handle_cancel(
        const std::shared_ptr<GoalHandlePlaceTag>)
    {
        RCLCPP_WARN(get_logger(), "PLACE cancellation requested");
        cancel_requested_.store(true);
        stopActiveMotion();
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(
        const std::shared_ptr<GoalHandlePlaceTag> goal_handle)
    {
        std::thread{
            std::bind(
                &PlaceActionServer::execute,
                this,
                std::placeholders::_1),
            goal_handle
        }.detach();
    }

    void execute(
        const std::shared_ptr<GoalHandlePlaceTag> goal_handle)
    {
        // 2026-11-17 (AMT travou no robo, 15h48): o ExecutionGuard e' solto ANTES de o
        // resultado sair, entao o pedido seguinte pode chegar (33 ms depois) com este
        // execute ainda destruindo as MoveGroupInterface; o novo ficou preso para sempre
        // criando a do gripper. Este lock e' o 1o local: so' e' solto depois de TUDO
        // deste execute ser destruido. (Hipotese: nao deu para tirar a pilha do processo.)
        std::lock_guard<std::mutex> escopo_do_execute(execute_scope_mutex_);
        ExecutionGuard execution_guard(*this);
        publishPlaceActive(true);
        const auto goal = goal_handle->get_goal();
        {
            std::string destino;
            if (!goal->container_color.empty()) {
                destino = " no container " + containerColorPt(goal->container_color);
            } else if (!goal->stack_on.empty()) {
                destino = " em cima de " + tagLabelName(goal->stack_on);
            }
            publishTaskLabel(
                "COLOCANDO " + tagLabelName(goal->tag_frame) + destino +
                (goal->ws.empty() ? std::string() : "  |  " + goal->ws));
        }

        // Fila de alcance (2026-08-28): estado por goal, zerado ANTES de
        // qualquer saida (o cancel antes de comecar tambem preenche o result).
        last_failure_unreachable_ = false;
        last_suggested_shift_m_ = 0.0;
        last_unreachable_targets_.clear();
        stack_arm_moved_ = false;
        container_arm_moved_ = false;
        surface_arm_moved_ = false;
        cube_left_on_table_ = false;
        post_release_check_.reset();

        auto result =
            std::make_shared<PlaceTag::Result>();

        // Fila de alcance: os campos de alcance saem preenchidos em TODOS os
        // desfechos (0/false por default). unreachable so e verdadeiro sem
        // entrega — o executor adia o objeto quando o ve. target_x/y ficam
        // como diagnostico sempre que a aproximacao chegou a montar alvos.
        const auto fill_reach_fields = [this, &result](bool physical_success)
            {
                result->unreachable = !physical_success && last_failure_unreachable_;
                result->suggested_base_shift_m =
                    result->unreachable ?
                    static_cast<float>(last_suggested_shift_m_) : 0.0f;
                if (!last_unreachable_targets_.empty()) {
                    result->target_x = static_cast<float>(last_unreachable_targets_.front().x());
                    result->target_y = static_cast<float>(last_unreachable_targets_.front().y());
                } else {
                    result->target_x = 0.0f;
                    result->target_y = 0.0f;
                }
            };

        const auto finish_failure =
            [this, &goal_handle, &result, &execution_guard, &fill_reach_fields](
                const std::string & message)
            {
                result->success = false;
                result->fail_reason = last_place_failure_reason_;
                fill_reach_fields(false);
                execution_guard.release();
                if (cancellationRequested() || goal_handle->is_canceling()) {
                    result->message = "Place cancelado: " + message;
                    goal_handle->canceled(result);
                } else {
                    result->message = message;
                    goal_handle->abort(result);
                }
            };
        const auto finish_skip =
            [this, &goal_handle, &result, &execution_guard, &fill_reach_fields](
                const std::string & message)
            {
                result->success = true;
                result->skipped = true;  // item 2.5: contrato explicito
                result->fail_reason = "tag_nao_esta_em_container";
                result->message = message;
                fill_reach_fields(true);
                publishStage(goal_handle, "skipped_missing_container_tag");
                speak("!Esse bloco nao esta no container, vou para a proxima");
                execution_guard.release();
                goal_handle->succeed(result);
            };

        if (cancellationRequested() || goal_handle->is_canceling()) {
            finish_failure("canceled before execution started");
            return;
        }

        last_place_failure_reason_.clear();
        last_surface_summary_.clear();
        reloadSlotParameters();
        reloadSurfaceParameters();
        pegar_obj_arrival_time_.reset();
        early_obstacles_.clear();
        last_slot_decision_.reset();
        container_plane_z_.reset();
        speak(
            "Iniciando a rotina de entregar a " +
            spokenTargetName(goal->tag_frame));

        // Auditoria 2026-08-07, item 1.2: resolver o container ANTES de
        // construir os MoveGroupInterfaces — o caminho de skip deixa de pagar
        // 1-2s de conexao e de segurar o flock do braco a toa.
        std::string container_pose;
        std::string lookup_error;
        if (!container_state_store_->findContainerByTag(
                goal->tag_frame,
                &container_pose,
                &lookup_error))
        {
            if (skip_missing_place_tag_) {
                finish_skip("Place pulado: tag '" + goal->tag_frame +
                    "' nao esta em nenhum container ocupado: " + lookup_error);
                return;
            }
            result->success = false;
            result->message = "Place failed: could not resolve container for tag '" +
                goal->tag_frame + "' from yaml: " + lookup_error;
            finish_failure(result->message);
            return;
        }
        speak("~Objeto localizado no " + spokenTargetName(container_pose));

        auto arm = interfaceFor("arm");
        auto gripper = interfaceFor("gripper");
        if (!arm || !gripper) {
            result->success = false;
            result->message =
                "Place failed: move_group indisponivel (MoveGroupInterface nao "
                "conectou em 15s) — stack de manipulacao no ar?";
            finish_failure(result->message);
            return;
        }
        setActiveInterfaces(arm, gripper);
        publishContainerPlaneZ(arm, goal);

        arm->setPoseReferenceFrame("base_footprint");
        arm->setPlanningTime(15.0);
        arm->setNumPlanningAttempts(20);
        arm->setMaxVelocityScalingFactor(1.0);
        arm->setMaxAccelerationScalingFactor(1.0);
        gripper->setMaxVelocityScalingFactor(1.0);
        gripper->setMaxAccelerationScalingFactor(1.0);

        const bool success =
            runPlaceCycle(
                arm,
                gripper,
                container_pose,
                goal->table_pose,
                goal_handle);

        // Fallback do contrato 2.5: nenhuma falha sai sem causa nomeada —
        // portas genericas de plan/execute viram "ik_ou_execucao_falhou".
        if (!success && last_place_failure_reason_.empty()) {
            last_place_failure_reason_ = "ik_ou_execucao_falhou";
        }
        // 2026-10-21: o cubo saiu da garra e ficou na mesa (correcao da
        // pilha): a entrega falhou, mas o container de bordo esta vazio de
        // fato - sem isto o proximo pick deste bloco iria procura-lo no pote.
        if (!success && cube_left_on_table_) {
            std::string err;
            if (container_state_store_->setEmpty(container_pose, &err)) {
                RCLCPP_WARN(
                    get_logger(), "[PLACE] cubo ficou na mesa - %s marcado vazio.",
                    container_pose.c_str());
            } else {
                RCLCPP_ERROR(
                    get_logger(), "[PLACE] cubo na mesa e nao consegui marcar %s vazio: %s",
                    container_pose.c_str(), err.c_str());
            }
        }
        // Fila de alcance (2026-08-28): saida cedo (alvo visto, sem IK, ainda
        // nao e a tentativa final, cubo ja devolvido ao container de bordo) —
        // vira skip com unreachable=true; o executor desloca a base e pede
        // este place de novo. Nunca chama setEmpty (o yaml continua occupied).
        const bool unreachable_bailout =
            !success && last_failure_unreachable_ &&
            unreachable_bailout_enabled_ && !goal->final_attempt;

        // Verificacao adversarial 2026-08-10: gravar o yaml ANTES de
        // responder um cancel tardio — entrega concluida com cancel na saida
        // deixava o container marcado 'occupied' com ele ja vazio.
        bool state_write_success = true;
        std::string state_write_error;
        if (success) {
            state_write_success =
                container_state_store_->setEmpty(container_pose, &state_write_error);
            if (!state_write_success) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Failed to update container state file %s: %s",
                    container_state_file_.c_str(),
                    state_write_error.c_str());
            }
        }

        if (cancellationRequested() || goal_handle->is_canceling()) {
            if (!success) {
                finish_failure("canceled during place cycle");
                return;
            }
            result->success = true;
            result->message = "Place completed (cancel recebido apos a entrega)";
            fill_reach_fields(true);
            execution_guard.release();
            goal_handle->canceled(result);
            return;
        }

        // Item 2.9 (espelho do pick): sucesso FISICO manda — falha de I/O do
        // yaml vira WARN + flag na mensagem, nunca aborta entrega feita.
        std::string slot_suffix;
        if (success && last_slot_decision_) {
            char buf[96];
            std::snprintf(
                buf, sizeof(buf), " [slot=%s margem=%+.1fcm]",
                last_slot_decision_->slot.c_str(), last_slot_decision_->margin * 100.0);
            slot_suffix = buf;
        }
        // Superficie livre (2026-10-21): motivo estruturado do planejador
        // (ex.: "sem_espaco: validas 0 (rejeitadas: borda 1200, ...)") na
        // mensagem, tenha o place caido nas poses fixas ou falhado.
        if (!last_surface_summary_.empty()) {
            slot_suffix += " [superficie: " + last_surface_summary_ + "]";
        }
        result->success = success;
        fill_reach_fields(success);
        if (success && state_write_success) {
            result->message = "Place completed" + slot_suffix;
        } else if (success && !state_write_success) {
            result->message =
                "Place completed (AVISO: falha ao gravar container yaml: " +
                state_write_error + ")" + slot_suffix;
            RCLCPP_WARN(
                get_logger(),
                "Place fisicamente OK mas o yaml de containers nao gravou: %s",
                state_write_error.c_str());
        } else {
            result->fail_reason = last_place_failure_reason_;
            result->message = "Place failed (" + last_place_failure_reason_ + ")" + slot_suffix;
        }

        if (result->success)
        {
            publishStage(goal_handle, "done");
            speak("!Entreguei o bloco");
            execution_guard.release();
            goal_handle->succeed(result);
        }
        else if (unreachable_bailout)
        {
            // Fila de alcance: nao e falha — o cubo esta de volta no
            // container de bordo e o executor desloca a base e volta.
            // success=true + skipped=true + unreachable=true (+ sugestao).
            publishStage(goal_handle, "skipped_unreachable");
            result->success = true;
            result->skipped = true;
            result->fail_reason = last_place_failure_reason_;
            char shift_txt[32];
            std::snprintf(
                shift_txt, sizeof(shift_txt), "%+.2f", last_suggested_shift_m_);
            result->message =
                "Place pulado: alvo visto mas fora de alcance (bloco devolvido ao " +
                container_pose + "; sugestao base " + std::string(shift_txt) + " m)";
            execution_guard.release();
            goal_handle->succeed(result);
        }
        else
        {
            speak("!Nao consegui entregar o bloco");
            finish_failure(result->message);
        }
    }


    void onDynamicJointState(
        const control_msgs::msg::DynamicJointState::SharedPtr message)
    {
        std::optional<double> motor6_effort;
        std::optional<double> motor7_effort;
        for (size_t i = 0; i < message->joint_names.size(); ++i) {
            if (i >= message->interface_values.size()) {
                break;
            }
            const auto & joint_name = message->joint_names[i];
            if (joint_name != "manip_joint6" && joint_name != "manip_joint7") {
                continue;
            }
            const auto & interface_value = message->interface_values[i];
            for (size_t j = 0; j < interface_value.interface_names.size(); ++j) {
                if (j >= interface_value.values.size()) {
                    break;
                }
                if (interface_value.interface_names[j] != "effort") {
                    continue;
                }
                if (joint_name == "manip_joint6") {
                    motor6_effort = interface_value.values[j];
                } else {
                    motor7_effort = interface_value.values[j];
                }
                break;
            }
        }
        if (!motor6_effort || !motor7_effort) {
            return;
        }
        std::lock_guard<std::mutex> lock(effort_mutex_);
        motor6_effort_ = *motor6_effort;
        motor7_effort_ = *motor7_effort;
        effort_update_time_ = std::chrono::steady_clock::now();
        ++effort_update_sequence_;
        effort_available_ = true;
    }

    struct GripperEffortSample
    {
        double motor6{0.0};
        double motor7{0.0};
        std::uint64_t sequence{0};
    };

    std::optional<GripperEffortSample> getFreshGripperEffort()
    {
        std::lock_guard<std::mutex> lock(effort_mutex_);
        if (!effort_available_) {
            return std::nullopt;
        }
        const auto age = std::chrono::steady_clock::now() - effort_update_time_;
        if (age > std::chrono::duration<double>(grasp_effort_max_age_)) {
            return std::nullopt;
        }
        return GripperEffortSample{
            std::abs(motor6_effort_),
            std::abs(motor7_effort_),
            effort_update_sequence_};
    }

    std::optional<GripperEffortSample> waitForFreshGripperEffort(
        const std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (cancellationRequested()) {
                return std::nullopt;
            }
            const auto sample = getFreshGripperEffort();
            if (sample) {
                return sample;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(20));
        }
        return std::nullopt;
    }

    bool verifyGraspByEffort(
        const GripperEffortSample & baseline,
        const std::string & cycle_name)
    {
        const auto deadline =
            std::chrono::steady_clock::now() +
            std::chrono::duration<double>(grasp_effort_sample_duration_);
        double motor6_sum = 0.0;
        double motor7_sum = 0.0;
        size_t sample_count = 0;
        std::uint64_t last_sequence = baseline.sequence;
        while (std::chrono::steady_clock::now() < deadline) {
            if (cancellationRequested()) {
                return false;
            }
            const auto sample = getFreshGripperEffort();
            if (sample && sample->sequence != last_sequence) {
                motor6_sum += sample->motor6;
                motor7_sum += sample->motor7;
                ++sample_count;
                last_sequence = sample->sequence;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(20));
        }
        if (sample_count == 0) {
            RCLCPP_ERROR(
                get_logger(),
                "[%s] verificacao de garra falhou: sem amostras de esforco",
                cycle_name.c_str());
            return false;
        }
        const double m6_avg = motor6_sum / static_cast<double>(sample_count);
        const double m7_avg = motor7_sum / static_cast<double>(sample_count);
        const bool m6_loaded =
            m6_avg >= grasp_min_effort_nm_ &&
            (m6_avg - baseline.motor6) >= grasp_min_effort_increase_nm_;
        const bool m7_loaded =
            m7_avg >= grasp_min_effort_nm_ &&
            (m7_avg - baseline.motor7) >= grasp_min_effort_increase_nm_;
        RCLCPP_INFO(
            get_logger(),
            "[%s] place grasp effort: M6 base=%.3f avg=%.3f; M7 base=%.3f "
            "avg=%.3f; samples=%zu",
            cycle_name.c_str(), baseline.motor6, m6_avg,
            baseline.motor7, m7_avg, sample_count);
        return m6_loaded && m7_loaded;
    }

    /// Fila de alcance (2026-08-28): o alvo (container/pilha) esta fora do
    /// alcance e o cubo ainda esta na garra — devolve-o ao container de
    /// bordo de onde saiu, pelo caminho inverso da busca: pegar_obj (se o
    /// braco saiu de la) -> pre_container -> <container_pose> -> abre a
    /// garra -> pre_container -> pegar_obj. O yaml do container continua
    /// occupied (o setEmpty so roda com entrega concluida), entao o proximo
    /// PlaceTag deste bloco, depois do ajuste da base, volta a busca-lo la.
    /// false = o cubo pode ter ficado na garra ou o braco fora de pegar_obj:
    /// o chamador aborta como falha_com_bloco_na_garra (sem unreachable).
    bool returnCubeToOnboardContainer(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string & container_pose,
        const std::shared_ptr<GoalHandlePlaceTag> & goal_handle)
    {
        RCLCPP_WARN(
            get_logger(),
            "[PLACE] alvo fora de alcance — devolvendo o bloco ao %s (yaml continua occupied).",
            container_pose.c_str());
        speak("Devolvendo o bloco ao " + spokenTargetName(container_pose));
        arm->setMaxAccelerationScalingFactor(1.0);

        if (container_arm_moved_ || stack_arm_moved_ || surface_arm_moved_) {
            // Braco em tag_direita/esquerda ou na pre-pose: volta ao caminho
            // validado (pegar_obj) antes de descer ao pote.
            publishStage(goal_handle, "returning_cube_pegar_obj");
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("pegar_obj");
            if (!planAndExecute(arm, "return cube: pegar_obj")) {
                return false;
            }
        }

        publishStage(goal_handle, "returning_cube_pre_container");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pre_container");
        if (!planAndExecute(arm, "return cube: pre_container")) {
            return false;
        }

        publishStage(goal_handle, "returning_cube_container");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(container_pose);
        if (!planAndExecute(arm, "return cube: " + container_pose)) {
            return false;
        }

        publishStage(goal_handle, "returning_cube_opening_gripper");
        gripper->setStartStateToCurrentState();
        // 2026-11-16 (pedido do operador): garra larga so' no home, ao
        // empilhar e ao olhar o container da mesa. No pote de bordo
        // os dedos largos esbarram nos vizinhos: volta a gripper_open.
        gripper->setNamedTarget("gripper_open");
        if (!planAndExecute(gripper, "return cube: open gripper")) {
            RCLCPP_ERROR(
                get_logger(),
                "[PLACE] a garra nao abriu dentro do %s — o bloco pode continuar na garra.",
                container_pose.c_str());
            return false;
        }
        // Conferencia so pelo valor ABSOLUTO do esforco (base zero, mesmo
        // padrao da saida do container da mesa): garra ainda carregada
        // depois de abrir = o bloco pode nao ter ficado no pote. Apenas
        // WARN — nada aqui reprova a devolucao.
        if (verify_grasp_effort_) {
            const auto sample = waitForFreshGripperEffort(std::chrono::milliseconds(600));
            if (sample) {
                GripperEffortSample zero = *sample;
                zero.motor6 = 0.0;
                zero.motor7 = 0.0;
                if (verifyGraspByEffort(zero, "RETURN-CUBE")) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[PLACE] esforco da garra ainda alto depois de abrir no %s — o bloco "
                        "pode nao ter ficado no container de bordo.",
                        container_pose.c_str());
                }
            } else {
                RCLCPP_WARN(
                    get_logger(),
                    "[PLACE] sem telemetria de esforco para conferir a devolucao — seguindo.");
            }
        }

        publishStage(goal_handle, "returning_cube_pre_container_out");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pre_container");
        if (!planAndExecute(arm, "return cube: pre_container (saida)")) {
            return false;
        }

        publishStage(goal_handle, "returning_cube_pegar_obj_final");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pegar_obj");
        if (!planAndExecute(arm, "return cube: pegar_obj (final)")) {
            return false;
        }
        RCLCPP_INFO(
            get_logger(),
            "[PLACE] bloco devolvido ao %s; braco em pegar_obj — pronto para o ajuste da base.",
            container_pose.c_str());
        return true;
    }

    bool runPlaceCycle(
        const std::shared_ptr<MoveGroupInterface> & arm,
        const std::shared_ptr<MoveGroupInterface> & gripper,
        const std::string& container_pose,
        const std::string& table_pose,
        const std::shared_ptr<GoalHandlePlaceTag>& goal_handle)
    {
        const auto goal = goal_handle->get_goal();
        const std::string place_ws = normalizedWs(goal->ws);

        // Opcional (decisao do operador 2026-08-21): olhar a mesa de GARRA
        // VAZIA antes de ir ao container, para o caso de o bloco carregado
        // ocluir tags em pegar_obj. Custa um movimento extra; falha aqui
        // nao reprova nada.
        {
            std::string why;
            if (slot_observe_empty_gripper_first_ &&
                slotSelectionApplies(table_pose, goal->ws, &why))
            {
                publishStage(goal_handle, "going_observe_pose");
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                if (planAndExecute(arm, "go pegar_obj (observar mesa)")) {
                    std::string enum_error;
                    const auto candidates = enumerateTableSlots(arm, table_pose, &enum_error);
                    if (!candidates.empty()) {
                        const rclcpp::Time arrival = this->get_clock()->now();
                        if (!observeTableObstacles(
                                goal->tag_frame, candidates.front().p, arrival, early_obstacles_))
                        {
                            return false;  // cancelado
                        }
                        RCLCPP_INFO(
                            get_logger(), "[SLOT] observacao de garra vazia: %zu obstaculo(s).",
                            early_obstacles_.size());
                    }
                } else {
                    RCLCPP_WARN(get_logger(), "[SLOT] nao cheguei a pegar_obj para observar — seguindo sem.");
                }
            }
        }

        // 2026-11-03: EMPILHAR - olha a base da pilha de garra vazia antes
        // de ir ao container (preObserveStackBase). Mesmos casos que chegam
        // ao placeStackedOnFrame com leitura de camera: nao vale para prateleira.
        stack_preseen_base_.reset();
        container_preseen_.reset();
        // 2026-11-09: a garra abre ANTES de olhar a base (ela ia abrir logo
        // em seguida de qualquer jeito).
        publishStage(goal_handle, "opening_gripper");
        gripper->setStartStateToCurrentState();
        // 2026-11-16 (pedido do operador): garra larga so' quando vai olhar a
        // base da pilha (stack_on) ou o container da mesa; place comum abre
        // em gripper_open.
        const bool garra_larga = !goal->stack_on.empty() || !goal->container_color.empty();
        gripper->setNamedTarget(garra_larga ? "gripper_full_open" : "gripper_open");
        if (!planAndExecute(gripper, "open gripper")) {
            return false;
        }
        if (stack_observe_before_pick_ && !goal->stack_on.empty() &&
            !isShelfPlaceTarget(table_pose))
        {
            // Slot da PP: tag no tampo, como a de referencia da pilha.
            const bool pp_slot = isPpSlot(goal->stack_on);
            const manip_task_execution::StackTargetKind kind = pp_slot ?
                manip_task_execution::StackTargetKind::kReference :
                manip_task_execution::classifyStackTarget(goal->stack_on, stack_reference_tag_ids_);
            if (!preObserveStackBase(arm, goal->stack_on, kind, goal_handle, pp_slot)) {
                return false;  // cancelado
            }
            if (last_failure_unreachable_) {
                return false;  // PP fora do eixo: a base anda antes; o bloco continua no pote
            }
        }

        // 2026-11-12: CONTAINER POR COR - acha o container e resolve a IK de
        // garra vazia antes de pegar o bloco (mesma ideia do preObserveStackBase).
        // Fora de alcance: sai pela fila de alcance SEM pegar nem devolver o bloco.
        if (container_observe_before_pick_ && !goal->container_color.empty() &&
            goal->stack_on.empty() &&
            !containerFrameForColor(goal->container_color).empty() &&
            !isShelfPlaceTarget(table_pose) && !isTfPlaceTarget(table_pose) &&
            normalizedWs(goal->ws).rfind("WS", 0) == 0)
        {
            const std::string cor = containerColorPt(goal->container_color);
            publishStage(goal_handle, "container_pre_observe");
            speak("~Olhando o container " + cor + " antes de pegar o bloco");
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("pegar_obj");
            if (planAndExecute(arm, "go pegar_obj (olhar o container)")) {
                container_arm_moved_ = false;
                const StackOutcome out = placeIntoContainer(
                    arm, goal->container_color, table_pose, goal_handle, /*dry_run=*/true);
                if (cancellationRequested()) {
                    return false;
                }
                if (out == StackOutcome::kUnreachable &&
                    tryUnreachableBailout(
                        goal_handle, container_tilt_ladder_deg_, "CONTAINER",
                        "O container " + cor + " esta fora do meu alcance"))
                {
                    return false;  // bloco continua no container de bordo
                }
                if (out != StackOutcome::kOk) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] nao achei/resolvi o container de garra vazia — releio com o bloco.");
                }
            } else {
                RCLCPP_WARN(
                    get_logger(),
                    "[CONTAINER] nao cheguei a pegar_obj para olhar o container — leio depois de pegar.");
            }
        }

        // 2026-11-12 (pedido do operador): a garra larga (full_open) e' so'
        // para enxergar; de garra vazia indo ao pre_container volta a
        // gripper_open (dedos largos esbarram no container de bordo).
        // 2026-11-26 (operador): a garra volta a gripper_open NO CAMINHO para o
        // pre_container (arm_with_gripper). Sem o grupo, ou se falhar: como antes.
        publishStage(goal_handle, "going_pre_container");
        if (!moveArmWithGripper("pre_container", "go pre_container")) {
            publishStage(goal_handle, "gripper_open_before_pre_container");
            gripper->setStartStateToCurrentState();
            gripper->setNamedTarget("gripper_open");
            if (!planAndExecute(gripper, "gripper_open antes do pre_container")) {
                RCLCPP_WARN(get_logger(), "[PLACE] garra nao voltou a gripper_open antes do pre_container — sigo.");
            }

            publishStage(goal_handle, "going_pre_container");
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("pre_container");
            if (!planAndExecute(arm, "go pre_container")) {
                return false;
            }
        }

        publishStage(goal_handle, "going_container");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget(container_pose);
        if (!planAndExecute(arm, "go " + container_pose)) {
            return false;
        }

        std::optional<GripperEffortSample> effort_before_close;
        if (verify_grasp_effort_ && verify_container_grasp_) {
            effort_before_close = waitForFreshGripperEffort(
                std::chrono::milliseconds(600));
            if (!effort_before_close) {
                last_place_failure_reason_ = "sem_telemetria_garra";
                speak("!Falha: sem leitura de forca da garra");
                return false;
            }
        }

        publishStage(goal_handle, "closing_gripper");
        gripper->setStartStateToCurrentState();
        gripper->setNamedTarget("gripper_close");
        if (!planAndExecute(gripper, "close gripper")) {
            last_place_failure_reason_ = "garra_nao_fechou";
            return false;
        }

        // Item 2.4: garra fechou no VAZIO dentro do container? Reabrir e
        // falhar com causa distinta — sem sucesso fantasma e sem setEmpty.
        if (verify_grasp_effort_ && verify_container_grasp_) {
            publishStage(goal_handle, "verifying_grasp");
            speak("~Conferindo o bloco pela garra");
            if (!verifyGraspByEffort(*effort_before_close, "PLACE")) {
                last_place_failure_reason_ = "garra_vazia_no_container";
                speak("!Falha: a garra nao achou o bloco no container");
                gripper->setStartStateToCurrentState();
                gripper->setNamedTarget("gripper_open");
                (void)planAndExecute(gripper, "reopen after empty container grasp");
                return false;
            }
            speak("!Bloco na garra");
        }

        publishStage(goal_handle, "returning_pre_container");
        arm->setStartStateToCurrentState();
        arm->setEndEffectorLink("tcp");
        arm->setNamedTarget("pre_container");
        if (!planAndExecute(arm, "return pre_container")) {
            last_place_failure_reason_ = "falha_com_bloco_na_garra";
            return false;
        }

        // Pedido do operador 2026-08-15: na PRATELEIRA o pegar_obj entre o
        // pre_container e o pirocao e desnecessario — vai direto
        // pre_container -> pirocao -> MesaSh. Mesa comum mantem o caminho
        // validado com pegar_obj.
        if (!isShelfPlaceTarget(table_pose)) {
            publishStage(goal_handle, "going_pegar_obj");
            std::array<double, 5> q_home{};
            const bool home_ok = namedPoseJoints(arm, "pegar_obj", q_home) ?
                moveToJointTargetJoint1Last(arm, q_home, "go pegar_obj") :
                [&]() {
                    arm->setStartStateToCurrentState();
                    arm->setEndEffectorLink("tcp");
                    arm->setNamedTarget("pegar_obj");
                    return planAndExecute(arm, "go pegar_obj");
                }();
            if (!home_ok) {
                last_place_failure_reason_ = "falha_com_bloco_na_garra";
                return false;
            }
            pegar_obj_arrival_time_ = this->get_clock()->now();
        }


        arm->setMaxAccelerationScalingFactor(1.0);
        
        publishStage(goal_handle, "going_table");
        if (!moveToPlaceTarget(arm, gripper, table_pose, goal_handle)) {
            // Fila de alcance (2026-08-28): alvo visto fora de alcance — o
            // cubo volta ao container de bordo antes de o goal sair como
            // skipped/unreachable (execute()). Se a devolucao falhar, vira a
            // falha de sempre (abort com o bloco na garra), sem unreachable.
            if (last_failure_unreachable_) {
                if (!returnCubeToOnboardContainer(arm, gripper, container_pose, goal_handle)) {
                    last_failure_unreachable_ = false;
                    last_place_failure_reason_ = "falha_com_bloco_na_garra";
                }
                return false;
            }
            if (last_place_failure_reason_.empty()) {
                last_place_failure_reason_ = "falha_com_bloco_na_garra";
            }
            return false;
        }
        arm->setMaxAccelerationScalingFactor(1.0);
        

        {
            publishStage(goal_handle, "opening_gripper_final");
            gripper->setStartStateToCurrentState();
            // 2026-11-17 (pedido do operador): na ENTREGA sempre gripper_open,
            // tambem na PP e na pilha (em 16/11 soltava largo com stack_on; na
            // PP os dedos largos esbarram nos blocos vizinhos).
            // 2026-11-17 (pedido do operador): DENTRO do container da mesa (por
            // cor) a garra solta em open_ct (as duas juntas em 0, caramelo.srdf)
            // e SO' ali. container_exit_pending_ = placeIntoContainer chegou.
            if (!(container_exit_pending_ && gripper->setNamedTarget("open_ct"))) {
                if (container_exit_pending_) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CONTAINER] pose 'open_ct' nao existe na SRDF carregada (relancar o "
                        "move_group?) - solto em gripper_open.");
                }
                gripper->setNamedTarget("gripper_open");
            }
            if (!planAndExecute(gripper, "open gripper final")) {
                last_place_failure_reason_ = "garra_nao_abriu_no_destino";
                return false;
            }
        }
        // 2026-10-19: o bloco tem morada nova (mesa, superficie, pilha ou
        // container) — o registro antigo dele em QUALQUER WS morre antes de
        // gravar o novo, senao vira obstaculo fantasma na outra mesa.
        if (slot_memory_enabled_ && !goal->tag_frame.empty()) {
            std::size_t removed = 0;
            std::string err;
            if (!container_state_store_->removeTableSlotsForTag(goal->tag_frame, &removed, &err)) {
                RCLCPP_WARN(get_logger(), "[SLOT] memoria: nao apaguei %s (%s).", goal->tag_frame.c_str(), err.c_str());
            } else if (removed > 0) {
                RCLCPP_INFO(get_logger(), "[SLOT] memoria: %zu registro(s) antigo(s) de %s removido(s) (bloco realocado).", removed, goal->tag_frame.c_str());
            }
        }
        recordSlotUsed(arm, place_ws, goal->tag_frame);

        // Soltou DENTRO do container (pedido do operador 25/08): os dedos
        // abertos batiam na parede e empurravam o container ao recolher.
        // Fecha a garra, sobe na vertical (j2/j3 ate' a pose de elevacao) e
        // so' depois volta a pegar_obj — j2/j3 primeiro, o resto em seguida.
        // Melhor esforco: o bloco ja' foi entregue.
        if (container_exit_pending_) {
            container_exit_pending_ = false;
            if (container_close_gripper_on_exit_) {
                std::optional<GripperEffortSample> base;
                if (verify_grasp_effort_) {
                    base = waitForFreshGripperEffort(std::chrono::milliseconds(600));
                }
                publishStage(goal_handle, "container_closing_gripper");
                gripper->setStartStateToCurrentState();
                const std::map<std::string, double> jt{
                    {"manip_joint6", container_exit_gripper_position_},
                    {"manip_joint7", container_exit_gripper_position_}};
                gripper->setJointValueTarget(jt);
                if (!planAndExecute(gripper, "close gripper after container release")) {
                    RCLCPP_WARN(get_logger(), "[CONTAINER] garra nao fechou apos soltar — saindo assim mesmo.");
                } else if (verify_grasp_effort_ && base) {
                    // Receio do operador (25/08): fechar pode pegar o bloco de
                    // volta. O esforco da garra denuncia: se carregou, reabre
                    // (o bloco cai de novo no container) e sai com a garra aberta.
                    publishStage(goal_handle, "container_verifying_empty");
                    // So' o valor ABSOLUTO conta: a leitura de base logo apos
                    // abrir ainda pode trazer o esforco da pega anterior
                    // (1,09 Nm visto em 25/08) e mascarar uma re-pega.
                    GripperEffortSample zero = *base;
                    zero.motor6 = 0.0;
                    zero.motor7 = 0.0;
                    if (verifyGraspByEffort(zero, "CONTAINER-EXIT")) {
                        RCLCPP_WARN(
                            get_logger(),
                            "[CONTAINER] a garra pegou o bloco de volta ao fechar — reabrindo e "
                            "saindo com a garra aberta.");
                        speak("Peguei o bloco de volta, vou soltar de novo");
                        gripper->setStartStateToCurrentState();
                        gripper->setNamedTarget("gripper_open");
                        (void)planAndExecute(gripper, "reopen after regrasp in container");
                    }
                }
            }
            if (stack_lift_q_) {
                publishStage(goal_handle, "container_lift_after_release");
                if (!moveToJointTarget(arm, *stack_lift_q_, "container lift after release")) {
                    RCLCPP_WARN(get_logger(), "[CONTAINER] subida vertical apos soltar falhou — recolhendo direto.");
                }
                stack_lift_q_.reset();
            }
            std::array<double, 5> q_rest{};
            if (namedPoseJoints(arm, "pegar_obj", q_rest)) {
                publishStage(goal_handle, "returning_pegar_obj_final");
                if (!moveToJointTargetJoints23First(arm, q_rest, "return pegar_obj after container")) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Entrega no container concluida mas o retorno a pegar_obj falhou — "
                        "braco pode estar estendido sobre a mesa.");
                    speak("!Entreguei, mas nao consegui recolher o braco");
                }
                return true;
            }
            // sem juntas de pegar_obj: cai no retorno generico abaixo
        }

        // Empilhou: sobe na vertical ate a pre-pose antes de recolher, para
        // nao arrastar a pilha com a garra aberta. Melhor esforco.
        if (stack_lift_q_) {
            publishStage(goal_handle, "stack_lift_after_release");
            if (!moveToJointTarget(arm, *stack_lift_q_, "stack lift after release")) {
                RCLCPP_WARN(
                    get_logger(),
                    "[STACK] subida apos soltar falhou — recolhendo direto.");
            }
            stack_lift_q_.reset();
        }

        // 2026-11-26: PP - confere onde o cubo caiu e, fora do furo, empurra com
        // os dedos. Melhor esforco: o bloco ja' foi entregue.
        if (pp_ajuste_) {
            ppAjustarCubo(arm, gripper, goal->tag_frame, goal_handle);
            pp_ajuste_.reset();
        }

        // 2026-10-21: verificacao apos soltar na pilha/referencia - le a tag
        // do cubo solto de cima; fora da tolerancia, re-pega e corrige UMA
        // vez. So' reprova se o cubo puder ter ficado na garra.
        if (post_release_check_ && stack_verify_after_release_) {
            const bool ok = verifyAndCorrectStackedCube(
                arm, gripper, goal->tag_frame, place_ws, goal_handle);
            post_release_check_.reset();
            if (!ok) {
                last_place_failure_reason_ = "falha_com_bloco_na_garra";
                return false;
            }
        }

        // Caminho inverso na prateleira (pedido do operador 2026-08-17):
        // sair pelo waypoint pirocao e PARAR nele — sem voltar a pegar_obj.
        // O proximo movimento da task (home/pre_container) parte do waypoint.
        // Melhor esforco — o bloco ja foi entregue, nada aqui reprova a
        // entrega.
        if (isShelfPlaceTarget(table_pose)) {
            publishStage(goal_handle, "returning_shelf_waypoint_final");
            if (!goToShelfWaypoint(
                    arm, "place shelf waypoint after " + table_pose)) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Entrega concluida mas o retorno ao waypoint %s falhou — "
                    "braco pode estar estendido sobre a prateleira.",
                    kShelfWaypointPose);
                speak("!Entreguei, mas nao consegui recolher o braco");
                return true;
            }
            // 2026-11-28 (operador: "quando ele volta do pirocao ele esta indo muito
            // rapido e ta arriscado quebrar algo"): o proximo no' (pick, home do BT,
            // outro place) saia do pirocao esticado a 1.0. Recolhe aqui ate' home na
            // velocidade da prateleira; falha nao reprova a entrega ja' feita.
            publishStage(goal_handle, "returning_home_shelf_slow");
            arm->setStartStateToCurrentState();
            arm->setEndEffectorLink("tcp");
            arm->setNamedTarget("home");
            if (!planAndExecuteShelfSlow(arm, "place shelf home depois do " + std::string(kShelfWaypointPose))) {
                RCLCPP_WARN(
                    get_logger(), "Entrega concluida; o recolhimento lento %s -> home falhou "
                    "(o proximo movimento parte do %s).", kShelfWaypointPose, kShelfWaypointPose);
            }
            return true;
        }

        publishStage(goal_handle, "returning_pegar_obj_final");
        std::array<double, 5> q_home{};
        const bool home_ok = namedPoseJoints(arm, "pegar_obj", q_home) ?
            moveToJointTargetJoint1Last(arm, q_home, "return pegar_obj") :
            [&]() {
                arm->setStartStateToCurrentState();
                arm->setEndEffectorLink("tcp");
                arm->setNamedTarget("pegar_obj");
                return planAndExecute(arm, "return pegar_obj");
            }();
        if (!home_ok) {
            // Verificacao adversarial 2026-08-10: a entrega JA aconteceu (a
            // garra abriu no destino) — reportar falha aqui corrompia o yaml
            // (container ficava 'occupied' vazio). Conta como sucesso e so
            // avisa que o braco pode ter ficado estendido.
            RCLCPP_ERROR(
                get_logger(),
                "Entrega concluida mas o retorno a pegar_obj falhou — braco "
                "pode estar estendido sobre a mesa.");
            speak("!Entreguei, mas nao consegui recolher o braco");
        }

        return true;
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<PlaceActionServer>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
