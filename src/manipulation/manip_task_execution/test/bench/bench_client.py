#!/usr/bin/env python3
"""Cliente da bancada do pick/place (2026-12-02, limpeza do manip_task_execution).

Manda uma sequencia fixa de goals de /pick_tag e /place_tag (braco mock, mundo
do fake_world.py) e grava, por cenario, a sequencia de stages do feedback (sem
repeticoes seguidas) e o resultado. A saida e' comparada com a linha de base
(test/bench/baseline/) para ver se a refatoracao mudou o comportamento.

Uso: python3 bench_client.py <arquivo_de_saida>
"""
import sys
import time

import rclpy
from my_robot_msgs.action import PickTag, PlaceTag
from rclpy.action import ActionClient
from rclpy.node import Node

TIMEOUT_S = 180.0

# (nome, action, campos do goal)
CENARIOS = [
    ('pick_mesa_tag5', 'pick', dict(tag_frame='tag_5', table_pose='Mesa10')),
    ('place_pose_fixa_tag5', 'place', dict(tag_frame='tag_5', table_pose='Mesa10')),
    ('pick_mesa_tag6', 'pick', dict(tag_frame='tag_6', table_pose='Mesa10')),
    ('place_superficie_ws1', 'place', dict(tag_frame='tag_6', table_pose='Mesa10', ws='WS_1')),
    ('pick_mesa_tag6_b', 'pick', dict(tag_frame='tag_6', table_pose='Mesa10')),
    ('place_container_azul', 'place', dict(tag_frame='tag_6', table_pose='Mesa10', ws='WS_3',
                                           container_color='BLUE')),
    ('pick_mesa_tag6_c', 'pick', dict(tag_frame='tag_6', table_pose='Mesa10')),
    ('place_pilha_sobre_tag5', 'place', dict(tag_frame='tag_6', table_pose='Mesa10', ws='WS_1',
                                             stack_on='tag_5')),
    ('pick_prateleira_tag9', 'pick', dict(tag_frame='tag_9', table_pose='MesaSh')),
    ('place_prateleira', 'place', dict(tag_frame='tag_9', table_pose='MesaSh', ws='SH_1')),
    ('pick_tag_inexistente', 'pick', dict(tag_frame='tag_77', table_pose='Mesa10')),
]


class Bench(Node):

    def __init__(self):
        super().__init__('bench_client')
        self.pick = ActionClient(self, PickTag, '/pick_tag')
        self.place = ActionClient(self, PlaceTag, '/place_tag')

    def rodar(self, acao, campos):
        cli, tipo = (self.pick, PickTag) if acao == 'pick' else (self.place, PlaceTag)
        if not cli.wait_for_server(timeout_sec=60.0):
            return ['SEM_SERVIDOR'], None
        stages = []

        def fb(msg):
            s = msg.feedback.current_stage
            if not stages or stages[-1] != s:
                stages.append(s)

        goal = tipo.Goal(**campos)
        fut = cli.send_goal_async(goal, feedback_callback=fb)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return stages + ['REJEITADO'], None
        rfut = gh.get_result_async()
        t0 = time.monotonic()
        while not rfut.done() and time.monotonic() - t0 < TIMEOUT_S:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not rfut.done():
            gh.cancel_goal_async()
            return stages + ['TIMEOUT'], None
        return stages, rfut.result().result


def main():
    saida = sys.argv[1]
    rclpy.init()
    node = Bench()
    with open(saida, 'w') as f:
        for nome, acao, campos in CENARIOS:
            t0 = time.monotonic()
            stages, r = node.rodar(acao, campos)
            dt = time.monotonic() - t0
            if r is None:
                res = 'sem resultado'
            else:
                res = (f'success={r.success} skipped={r.skipped} unreachable={r.unreachable} '
                       f'fail_reason={r.fail_reason!r}')
            f.write(f'## {nome} ({acao})\n')
            f.write(f'resultado: {res}\n')
            f.write('stages: ' + ' > '.join(stages) + '\n\n')
            f.flush()
            print(f'{nome}: {res} ({dt:.0f} s, {len(stages)} stages)', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
