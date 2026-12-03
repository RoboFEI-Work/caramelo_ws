// Contas puras do pick/place (manip_utils, 2026-12-02).
#include <gtest/gtest.h>

#include <cmath>

#include "manip_task_execution/manip_utils.hpp"

using namespace manip_task_execution;  // NOLINT

TEST(ManipUtils, WrapAngleFicaEmMenosPiAtePi)
{
  EXPECT_NEAR(wrapAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-12);
  EXPECT_NEAR(wrapAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(wrapAngle(0.3), 0.3, 1e-12);
  EXPECT_NEAR(wrapAngle(5.0 * M_PI), M_PI, 1e-9);
}

TEST(ManipUtils, EscadaComecaNaVerticalEIgnoraForaDaFaixa)
{
  const auto t = tiltLadderRad({15.0, 0.0, 30.0, 90.0, -5.0});
  ASSERT_EQ(t.size(), 3u);
  EXPECT_DOUBLE_EQ(t[0], 0.0);
  EXPECT_NEAR(t[1], 15.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(t[2], 30.0 * M_PI / 180.0, 1e-12);
  EXPECT_EQ(tiltLadderRad({}).size(), 1u);
}

TEST(ManipUtils, EixoDaPpSaiDoRoboParaATag)
{
  // Tag a' frente (+y no frame do braco), yaw 0: o eixo vira +y (90 graus).
  const Eigen::Vector3d e = ppAxisAwayFromRobot(Eigen::Vector3d(0.0, 0.35, 0.0), 0.0);
  EXPECT_NEAR(e.x(), 0.0, 1e-9);
  EXPECT_NEAR(e.y(), 1.0, 1e-9);
  EXPECT_NEAR(e.z(), 0.0, 1e-12);
  // Yaw da tag girado 10 graus: o eixo segue o lado da tag mais perto do raio.
  const double y10 = 10.0 * M_PI / 180.0;
  const Eigen::Vector3d g = ppAxisAwayFromRobot(Eigen::Vector3d(0.0, 0.35, 0.0), y10);
  EXPECT_NEAR(std::atan2(g.y(), g.x()), M_PI / 2.0 + y10, 1e-9);
  // Camera para a frente: dedos a -90 graus do eixo.
  EXPECT_NEAR(ppCameraForwardYaw(e), 0.0, 1e-9);
}

TEST(ManipUtils, ChaveValor)
{
  EXPECT_DOUBLE_EQ(parseKeyValue("ok=1 dx=0.012 dy=-0.003", "dx", 9.0), 0.012);
  EXPECT_DOUBLE_EQ(parseKeyValue("ok=1 dx=0.012 dy=-0.003", "dy", 9.0), -0.003);
  EXPECT_DOUBLE_EQ(parseKeyValue("ok=1", "dz", 9.0), 9.0);
  EXPECT_DOUBLE_EQ(parseKeyValue("dz=abc", "dz", 9.0), 9.0);
}

TEST(ManipUtils, NomeDaEstacao)
{
  EXPECT_EQ(normalizedWs("  ws_1 "), "WS_1");
  EXPECT_EQ(normalizedWs("SH_2"), "SH_2");
  EXPECT_EQ(normalizedWs(""), "");
}
