#!/usr/bin/env bash
# Bancada do pick/place com o braco MOCK (2026-12-02, limpeza do manip_task_execution).
#
# Sobe manip_stack.launch.py use_mock_hardware:=true (RSP + ros2_control mock +
# move_group + pick/place no PC, sem camera/visao/voz), o mundo falso de TF e o
# cliente com os cenarios. Tudo ISOLADO: ROS_DOMAIN_ID=88, so' localhost, HOME
# temporario (o launch reseta ~/.config/caramelo/container_states.yaml e a
# bancada nao pode tocar no do robo). Processos mortos pelo grupo no fim.
#
# Uso: run_pick_place_mock.sh <arquivo_de_saida>
# Compare com: diff baseline/stages_pos_limpeza.txt <arquivo_de_saida>
# (baseline/stages_etapa0.txt = antes da limpeza de 2026-12-02; hoje igual ao
#  stages_pos_limpeza.txt, desde que a escolha de slot por camera voltou.)
set -u
SAIDA="$(realpath -m "${1:?uso: $0 <arquivo_de_saida>}")"
AQUI="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$AQUI/../../../../.." && pwd)"
TMPHOME="$(mktemp -d /tmp/bench_pickplace_home.XXXX)"
LOGS="${SAIDA%.*}_logs"
mkdir -p "$LOGS"

cat > "$TMPHOME/env.sh" <<EOF
source /opt/ros/jazzy/setup.bash
[ -f /home/$(id -un)/caramelo_hardware_ws/install/local_setup.bash ] && source /home/$(id -un)/caramelo_hardware_ws/install/local_setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
EOF

rodar() {  # roda em ambiente limpo, HOME temporario
  env -i HOME="$TMPHOME" PATH=/usr/bin:/bin bash -c "source '$TMPHOME/env.sh'; $*"
}
# Com job control (set -m) cada job em segundo plano ganha um grupo de
# processos proprio com PGID = $!: o kill -- -PGID do fim pega o launch e todos
# os filhos (move_group, pick, place, ros2_control...).
set -m
rodar_grupo() {  # idem, num grupo de processos proprio (morto inteiro no fim)
  env -i HOME="$TMPHOME" PATH=/usr/bin:/bin bash -c "source '$TMPHOME/env.sh'; $*"
}

rodar_grupo "exec ros2 launch manip_bringup manip_stack.launch.py use_mock_hardware:=true \
  use_camera:=false use_apriltag:=false use_container_detector:=false \
  use_surface_detector:=false use_vision_debug:=false use_task_viewer:=false \
  use_commander:=false use_perception_gate:=false use_audio:=false \
  use_rviz_manip:=false verify_grasp_effort:=false" > "$LOGS/stack.log" 2>&1 &
PID_STACK=$!
rodar_grupo "exec python3 '$AQUI/fake_world.py'" > "$LOGS/fake_world.log" 2>&1 &
PID_MUNDO=$!

limpar() {
  for p in $PID_MUNDO $PID_STACK; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 5
  for p in $PID_MUNDO $PID_STACK; do kill -9 -- "-$p" 2>/dev/null; done
  rm -rf "$TMPHOME"
}
trap limpar EXIT

# espera o move_group
for _ in $(seq 1 90); do
  grep -q "You can start planning now" "$LOGS/stack.log" && break
  sleep 1
done
sleep 5
set +m
rodar "python3 '$AQUI/bench_client.py' '$SAIDA'"
echo "saida: $SAIDA  (logs em $LOGS)"
