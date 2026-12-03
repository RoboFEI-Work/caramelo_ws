// Contas puras do pick/place (contrato em manip_utils.hpp): angulo em
// [-pi, pi], escada de inclinacao em rad, eixo e yaw da mesa de precisao,
// leitura de "chave=valor" e nome da estacao normalizado.
#include "manip_task_execution/manip_utils.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

namespace manip_task_execution
{

double wrapAngle(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

std::vector<double> tiltLadderRad(const std::vector<double> & ladder_deg)
{
  std::vector<double> tilts{0.0};
  for (const double t : ladder_deg) {
    if (t > 0.0 && t < 90.0) {
      tilts.push_back(t * M_PI / 180.0);
    }
  }
  return tilts;
}

Eigen::Vector3d ppAxisAwayFromRobot(const Eigen::Vector3d & tag_p, double tag_yaw)
{
  const double raio = std::atan2(tag_p.y(), tag_p.x());
  const double a = tag_yaw + std::round((raio - tag_yaw) / (M_PI / 2.0)) * (M_PI / 2.0);
  return Eigen::Vector3d(std::cos(a), std::sin(a), 0.0);
}

double ppCameraForwardYaw(const Eigen::Vector3d & away_axis)
{
  return std::atan2(away_axis.y(), away_axis.x()) - M_PI / 2.0;
}

double parseKeyValue(const std::string & msg, const std::string & chave, double padrao)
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

std::string normalizedWs(std::string ws)
{
  const auto not_space = [](unsigned char c) {return !std::isspace(c);};
  ws.erase(ws.begin(), std::find_if(ws.begin(), ws.end(), not_space));
  ws.erase(std::find_if(ws.rbegin(), ws.rend(), not_space).base(), ws.end());
  for (char & c : ws) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return ws;
}

}  // namespace manip_task_execution
