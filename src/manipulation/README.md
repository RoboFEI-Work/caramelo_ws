# src/manipulation — pacotes de manipulação do Caramelo (PC)

Nove pacotes. Os **vivos** no fluxo de competição estão em negrito; os demais são a
bancada standalone de 2026-07 (braço sozinho), mantidos só como referência.

| Pacote | Papel |
|---|---|
| **`manip_bt`** | Cérebro da missão (BehaviorTree.CPP v3). `task_planner` traduz o YAML da competição (formato oficial 2026 do @Work Commander — `missions/tasks geradas/`, `docs/guia_missoes.md` §3.2 — e os dois anteriores) em ações; `bt_yaml_executor` monta e tica a árvore (folhas `GoToWS`, `PickTag`, `PlaceTag`, `ReachQueue` + `NudgeBase`, `Amt1Sort`, `GoToNamedPose`). `MissionMapConfig` lê `docking.yaml`, `service_areas.yaml` e `ws_table_mapping.yaml` da pasta do mapa. Teste do planner sobre os arquivos oficiais: `colcon test --packages-select manip_bt --ctest-args -R formato2026`. |
| **`manip_task_execution`** | Nós C++ que movem o braço (MoveIt `MoveGroupInterface` + IK própria): `mtc_pick_action_node` → nó `pick_action_server` → action `/pick_tag`; `mtc_place_action_node` → `place_action_server` → `/place_tag`. Apesar do prefixo `mtc`, nenhum usa MoveIt Task Constructor. A AMT (`/amt1_sort`) é servida pelo `amt_sort_node.py` do `manip_bringup`. Mapa dos arquivos e fluxo: [seção abaixo](#por-dentro-do-manip_task_execution). |
| **`my_robot_msgs`** | Interfaces de manipulação (nome genérico herdado do template; não renomear sem coordenar com o `caramelo_hardware_ws`, que também as usa): actions `PickTag`, `PlaceTag`, `Amt1Sort`. |
| **`manip_bringup`** | `launch/manip_stack.launch.py` (incluído por `caramelo_bringup/robot_manipulation.launch.py`): `move_group`, `commander`, reset dos containers de bordo, os 3 action nodes, RealSense, `apriltag_node` (`config/tags_36h11.yaml`), `container_detector_node.py` (containers por cor → TF `ct_vermelho`/`ct_azul`), `workstation_surface_node.py` (mapa top-down da mesa), `vision_debug_node.py` (câmera anotada com tags/containers/mapa em `/manip/vision_debug/image`, só processa com espectador), `perception_gate_node.py` (opt-in); braço mock no PC com `use_mock_hardware:=true`. Configs em `config/`; pytest sem ROS em `test/`. |
| **`manip_moveit_config`** | Configuração MoveIt do braço. Vivo: `launch/move_group_caramelo.launch.py` + `config/caramelo.srdf` (poses nomeadas `home`, `pegar_obj`, `Mesa*`, `tag_*`, `container*`), `kinematics.yaml` (pick_ik). `move_group.launch.py` e `config/manip.*` são a bancada standalone do Setup Assistant. |
| **`manip_commander`** | Executável `commander`: nó que assina `open_gripper`, `go_to_joint_target`, `go_to_pose_target`, `go_to_named_target` e executa via MoveIt (API de teleop manual; sobe no `manip_stack`). |
| `manip_description` | URDF/meshes do braço **sozinho** para a bancada standalone; o robô real usa `caramelo_description` (`caramelo_hardware_ws`). Ver `manip_description/README.md`. |
| `manip_hardware` | Cópia do plugin ros2_control do braço da Pi; no PC nunca roda (braço mock). Ver `manip_hardware/README.md`. |

## Por dentro do `manip_task_execution`

Desde 2026-12-02 (limpeza pós-competição, branch `limpeza_ws`), cada nó é um header com a
classe + um `.cpp` por assunto, e o que o pick e o place tinham em dobro fica em `core/`.
Todo arquivo começa com um comentário dizendo o que faz. A voz (`manip_audio`) foi removida.

### Pick (`src/pick/`) — action `/pick_tag`

| Arquivo | O que faz |
|---|---|
| `pick_action_server.hpp` | Declaração da classe `PickActionServer` (membros e parâmetros). |
| `pick_main.cpp` | `main` do nó. |
| `pick_params.cpp` | Construtor: parâmetros, action, TF, MoveGroupInterface e as peças de `core/`. |
| `pick_server.cpp` | Ciclo de vida do goal: aceitar/cancelar, lock, `execute()` e o resultado. |
| `pick_cycle.cpp` | O ciclo: achar a tag → aproximar → fechar a garra → conferir pelo esforço → subir → guardar no container de bordo. |
| `pick_table.cpp` | Pick na mesa: IK própria com escada de inclinações, conferência da ponta pela FK, "fora de alcance" com sugestão de deslocamento da base. |
| `pick_shelf.cpp` | Pick na prateleira (MesaSh): ré da base, IK a 45°, entrar e sair sem raspar. |
| `pick_tag_search.cpp` | Tag fora da imagem: apontar a junta 1 para onde foi vista, poses de observação, varredura. |

Todas as tentativas usam a IK própria, cada uma com uma leitura nova da tag (a tentativa
pelo MoveIt/pick_ik saiu em 2026-12-02).

### Place (`src/place/`) — action `/place_tag`

| Arquivo | O que faz |
|---|---|
| `place_action_server.hpp` | Declaração da classe `PlaceActionServer`. |
| `place_main.cpp` | `main` do nó. |
| `place_params.cpp` | Construtor e parâmetros; `reload*Parameters` releem a cada goal (vale `ros2 param set`). |
| `place_server.cpp` | Ciclo de vida do goal e `runPlaceCycle` (tirar o cubo do container de bordo → alvo → soltar → voltar → gravar onde soltou). |
| `place_target.cpp` | Classifica o alvo e escolhe o caminho (mesa, prateleira, container, tag); waypoint da prateleira; devolver o cubo ao container se não der para entregar. |
| `place_surface.cpp` | Superfície livre: mapa do tampo (`workstation_surface_node`) + `surface_place_planner` + IK; frente da mesa conferida pelo LiDAR. |
| `place_table_slots.cpp` | Escolha de slot pela câmera entre `MesaX` / `MesaX.N` (o mais longe das tags vistas e dos lugares já usados). |
| `place_table_memory.cpp` | Obstáculos vistos na mesa (TF), memória dos lugares usados por WS, erro real da ponta pela FK. |
| `place_stack.cpp` | Empilhamento (`stack_on`): base da pilha pela mediana/memória e altura do próximo nível. |
| `place_stack_check.cpp` | Depois de empilhar: mede onde o cubo ficou e grava (não corrige). |
| `place_pp.cpp` | Mesa de precisão: furo e cubo pela câmera (`pp_furo_node`), soltar e empurrar com os dedos se ficou fora. |
| `place_container.cpp` | Container por cor (`ct_vermelho`/`ct_azul`): lugar dentro dele, altura e soltura. |

Place na **mesa comum de uma `WS_*`** (`place_target.cpp`):

```
superfície livre pela câmera (surface_place_enabled, launch place_surface_planner)
  └─ sem entrega → escolha de slot pela câmera entre MesaX / MesaX.N (slot_selection_enabled, launch place_slot_selection)
        └─ fora da guarda (sem ws, mesa fora de slot_table_poses, flag off) → pose fixa MesaX
```

Prateleira (`MesaSh*`) vai por pose fixa, passando pelo waypoint e em velocidade reduzida.

### Comum (`src/core/`, lib `manip_core`) e libs puras

| Arquivo | O que faz |
|---|---|
| `core/arm_motion` | `ArmMotion`: MoveGroupInterface, planejar/executar com prazo + espera de assentar (`arm_settle.hpp`), movimentos por juntas em duas etapas, braço + garra juntos. |
| `core/tag_perception` | `TagPerception`: tag pelo TF só se recente, espera, mediana, espera da câmera. |
| `core/gripper_effort` | `GripperEffort`: a garra fechou sobre o objeto? (esforço em `/dynamic_joint_states`). |
| `core/action_feedback.hpp` | Stage no feedback, espera interrompível, tópicos `pick_active`/`place_active` e rótulo da tarefa. |
| `custom_ik` | IK numérica própria do braço (5 GDL). Conferência: `ros2 run manip_task_execution custom_ik_check`. |
| `reach_shift` | Quanto deslocar a base de lado para a IK alcançar (fila de alcance). |
| `surface_place_planner` | Ponto livre no mapa da mesa respeitando o rulebook. |
| `place_precision` | Contas do empilhamento. |
| `container_state_store` | Estado dos containers de bordo + memória de slots (`~/.config/caramelo/container_states.yaml`). |
| `manip_utils` | Contas pequenas (ângulo, escada de inclinação, eixo da PP, `chave=valor`, nome da WS). |
| `manipulator_execution_lock.hpp` | `flock` para só um nó mover o braço por vez. |

As libs puras têm gtest em `test/` (`test_*.cpp`); a bancada com braço mock fica em `test/bench/`.

## Fluxo de uma missão

```
missions/task_X.yaml
  └─ ros2 run caramelo_navigation run_mission --map-name <mapa> --task missions/task_X.yaml
       ├─ task_planner  <competicao.yaml> <actions.yaml> <tags_36h11.yaml> <ws_table_mapping.yaml>
       │     → ~/.ros/caramelo_missions/<data>_actions.yaml  (goto / pick / place / amt1_sort / home)
       └─ bt_yaml_executor <actions.yaml> --ros-args -p map_folder:=...   [--dry-run]
             ├─ GoToWS      → undock → NavigateToPose → DockRobot → align_to_dock (dock_align_node)
             ├─ PickTag     → /pick_tag   (pick_action_server)
             ├─ PlaceTag    → /place_tag  (place_action_server)
             ├─ ReachQueue  → adia o que está fora de alcance; NudgeBase → nudge_base (dock_align_node)
             ├─ Amt1Sort    → /amt1_sort  (amt_sort_node.py do manip_bringup; cliente de pick/place/nudge)
             └─ GoToNamedPose → MoveIt direto (home)
```

Um só nó move o braço por vez: `flock` em `/tmp/caramelo_manip_action.lock`
(`manipulator_execution_lock.hpp`). Estado dos containers de bordo e memória de slots por
WS: `~/.config/caramelo/container_states.yaml` (zerado a cada launch).

Como roda na competição: `ros2 launch caramelo_bringup robot_manipulation.launch.py
map_name:=<mapa>` e depois o `run_mission` acima. Guia do operador: `docs/guia_missoes.md`.

## Testes de bancada (sem robô)

- gtest das libs: `colcon test --packages-select manip_task_execution --ctest-args -R 'test_'`
  (sem o filtro, o lint uncrustify falha); `colcon test --packages-select manip_bt
  --ctest-args -R test_reach_queue`.
- pytest sem ROS: `python3 -m pytest src/manipulation/manip_bringup/test -q`.
- Bancada do pick/place com o braço mock (domínio 88, HOME temporário):
  `src/manipulation/manip_task_execution/test/bench/run_pick_place_mock.sh <saida.txt>`;
  compare com `test/bench/baseline/stages_pos_limpeza.txt`.
- Missão com fakes em `manip_bt/test/` (`ROS_DOMAIN_ID=99`, nunca encostam no robô), com
  `fake_nav_actions.py` + `fake_pick_place.py`: `run_reach_queue_scenario.sh` (fila de
  alcance), `run_pose_gate_scenario.sh` (gate de pose do GoToWS), `run_replan_scenario.sh`,
  `run_retry_scenario.sh` (falha desde 2026-11-20: ainda espera a ordem antiga "place antes de
  pick" na re-tentativa) e `run_amt_scenario.sh` (AMT com a mesa falsa `fake_amt_mesa.py`);
  fixtures de YAML em `manip_bt/test/fixtures/`.
- Detectores offline numa foto: `ros2 run manip_bringup container_detector_node.py --image
  foto.png --out overlay.png` e `ros2 run manip_bringup workstation_surface_node.py --image
  foto.png ...` (`docs/containers_por_cor.md`, `docs/place_superficie_livre.md`).
- Ver o que a câmera enxerga no robô: `ros2 run rqt_image_view rqt_image_view
  /manip/vision_debug/image` (`docs/guia_missoes.md` §6.1).
- Missão em mock no PC: `robot_manipulation.launch.py use_mock_hardware:=true` +
  `run_mission ... --simulate-nav`.
