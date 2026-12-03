# move_group so' do braco (sem a base), gerado pelo MoveIt Setup Assistant.
# No robo use o manip_stack.launch.py (manip_bringup), que sobe o move_group
# do Caramelo completo.
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("manip", package_name="manip_moveit_config").to_moveit_configs()
    return generate_move_group_launch(moveit_config)
