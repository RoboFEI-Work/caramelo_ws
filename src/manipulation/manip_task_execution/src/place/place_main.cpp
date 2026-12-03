// main do no place_action_server (action /place_tag): sobe o
// PlaceActionServer e gira o no (o execute de cada goal roda numa thread propria).
#include "place_action_server.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<PlaceActionServer>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
