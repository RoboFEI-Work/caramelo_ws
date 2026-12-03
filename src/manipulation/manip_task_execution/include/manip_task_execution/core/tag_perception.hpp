// TagPerception: leitura das tags (e containers) pelo TF, com a exigencia de
// deteccao RECENTE, e espera da camera voltar a streamar (2026-12-02, limpeza:
// antes era uma copia no pick e outra no place).
//
// Parametros (declarados aqui): max_tag_age_sec, tf_cache_sec, camera_info_topic,
// perception_warmup_timeout.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace manip_task_execution
{

class TagPerception
{
public:
  /// `default_tf_cache_sec`: o pick guarda 120 s (aponta a j1 para a ultima
  /// pose vista da tag); o place usa os 10 s padrao do TF.
  TagPerception(
    rclcpp::Node & node, std::function<bool()> cancelled, double default_tf_cache_sec);

  tf2_ros::Buffer & tf() {return *buffer_;}
  const std::shared_ptr<tf2_ros::Buffer> & tfBuffer() const {return buffer_;}
  double maxTagAge() const {return max_tag_age_s_;}

  /// Ultima transform disponivel (pode estar velha). Lanca tf2::TransformException.
  geometry_msgs::msg::TransformStamped lookup(
    const std::string & reference_frame, const std::string & frame) const;
  /// true = a transform tem idade entre kMinAge e max_tag_age_sec.
  bool isFresh(const geometry_msgs::msg::TransformStamped & tf) const;
  /// Espera uma deteccao RECENTE do frame (robo movel + camera no braco:
  /// TF velha = alvo fantasma). false em timeout ou cancelamento.
  bool waitFresh(
    const std::string & reference_frame, const std::string & frame,
    geometry_msgs::msg::TransformStamped & out, std::chrono::milliseconds timeout,
    std::chrono::milliseconds retry_period, const std::string & cycle_name) const;
  /// Mediana de varias deteccoes distintas numa janela `dwell` (so' as vistas
  /// depois de `not_before`); recusa dispersao acima de `max_spread_m`.
  bool sampleMedian(
    const std::string & reference_frame, const std::string & frame,
    geometry_msgs::msg::TransformStamped & out, std::chrono::milliseconds timeout,
    std::chrono::milliseconds dwell, const std::optional<rclcpp::Time> & not_before,
    std::size_t min_samples, double max_spread_m, const std::string & cycle_name) const;
  /// Gate da percepcao: espera a camera voltar a entregar frames. Custo zero
  /// com a camera ja streamando ou sem camera no grafo. Nunca reprova.
  void waitForCameraStream(const std::string & cycle_name) const;

  /// Carimbo no futuro alem disto = relogio da camera fora de sincronia
  /// (2026-11-16: carimbo adiantado cruzava a tag com a pose do braco de outro instante).
  static constexpr double kMinAge = -0.15;

  static double yaw(const geometry_msgs::msg::TransformStamped & tf);
  static Eigen::Vector3d position(const geometry_msgs::msg::TransformStamped & tf);

private:
  bool cancelled() const {return cancelled_ && cancelled_();}
  bool sleep(std::chrono::milliseconds d) const;

  rclcpp::Node & node_;
  std::function<bool()> cancelled_;
  double max_tag_age_s_{1.0};
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::string camera_info_topic_;
  double warmup_timeout_s_{6.0};
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  std::atomic<std::uint64_t> camera_info_count_{0};
  std::atomic<std::int64_t> camera_info_last_ns_{0};
};

}  // namespace manip_task_execution
