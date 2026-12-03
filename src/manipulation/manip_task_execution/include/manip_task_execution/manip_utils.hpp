// Contas pequenas e puras usadas pelo pick e pelo place (2026-12-02, limpeza:
// antes eram metodos estaticos espalhados nos nos, um deles duplicado).
// Sem ROS: testadas por gtest (test/test_manip_utils.cpp).
#pragma once

#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace manip_task_execution
{

/// Angulo em (-pi, pi].
double wrapAngle(double a);

/// Escada de inclinacao da ferramenta em radianos: sempre comeca em 0
/// (vertical) e acrescenta os graus de `ladder_deg` em (0, 90), na ordem.
std::vector<double> tiltLadderRad(const std::vector<double> & ladder_deg);

/// Mesa de precisao: eixo no tampo, saindo do robo para a tag do slot, alinhado
/// ao lado da tag (multiplo de 90 graus do yaw dela) mais perto do raio
/// braco->tag. `tag_p` no frame da base do braco.
Eigen::Vector3d ppAxisAwayFromRobot(const Eigen::Vector3d & tag_p, double tag_yaw);

/// Yaw dos dedos que deixa a camera do punho olhando para alem do cubo.
double ppCameraForwardYaw(const Eigen::Vector3d & away_axis);

/// Valor numerico de "chave=valor" numa mensagem de texto; `padrao` se faltar.
double parseKeyValue(const std::string & msg, const std::string & chave, double padrao);

/// Nome de estacao sem espacos nas pontas e em maiusculas ("ws_1 " -> "WS_1").
std::string normalizedWs(std::string ws);

}  // namespace manip_task_execution
