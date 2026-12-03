// main do no pick_action_server (action /pick_tag): sobe o PickActionServer
// e gira o no (o execute de cada goal roda numa thread propria).
#include "pick_action_server.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PickActionServer>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
