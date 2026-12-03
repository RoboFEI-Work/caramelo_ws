// TagPerception (contrato em core/tag_perception.hpp): busca a pose de uma
// tag no TF so' se a deteccao for recente, espera ate ela aparecer, tira a
// mediana de varias leituras e espera a camera do punho comecar a mandar
// imagem.
#include "manip_task_execution/core/tag_perception.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <tf2/exceptions.h>

#include "manip_task_execution/custom_ik.hpp"

namespace manip_task_execution
{

TagPerception::TagPerception(
  rclcpp::Node & node, std::function<bool()> cancelled, double default_tf_cache_sec)
: node_(node), cancelled_(std::move(cancelled))
{
  max_tag_age_s_ = node_.declare_parameter<double>("max_tag_age_sec", 1.0);
  const double cache_s = node_.declare_parameter<double>("tf_cache_sec", default_tf_cache_sec);
  buffer_ = std::make_shared<tf2_ros::Buffer>(
    node_.get_clock(), tf2::durationFromSec(std::max(10.0, cache_s)));
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

  camera_info_topic_ = node_.declare_parameter<std::string>(
    "camera_info_topic", "/camera/camera/color/camera_info");
  warmup_timeout_s_ = node_.declare_parameter<double>("perception_warmup_timeout", 6.0);
  // Contador de camera_info (mensagem pequena, mesma taxa da imagem) = "a
  // camera esta entregando frame".
  camera_info_sub_ = node_.create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr) {
      camera_info_count_.fetch_add(1, std::memory_order_relaxed);
      camera_info_last_ns_.store(
        std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
    });
}

geometry_msgs::msg::TransformStamped TagPerception::lookup(
  const std::string & reference_frame, const std::string & frame) const
{
  return buffer_->lookupTransform(
    reference_frame, frame, tf2::TimePointZero, tf2::durationFromSec(0.5));
}

bool TagPerception::isFresh(const geometry_msgs::msg::TransformStamped & tf) const
{
  const double age = (node_.get_clock()->now() - rclcpp::Time(tf.header.stamp)).seconds();
  return age <= max_tag_age_s_ && age >= kMinAge;
}

bool TagPerception::sleep(std::chrono::milliseconds d) const
{
  const auto deadline = std::chrono::steady_clock::now() + d;
  while (std::chrono::steady_clock::now() < deadline) {
    if (cancelled()) {
      return false;
    }
    rclcpp::sleep_for(std::min(d, std::chrono::milliseconds(50)));
  }
  return true;
}

bool TagPerception::waitFresh(
  const std::string & reference_frame, const std::string & frame,
  geometry_msgs::msg::TransformStamped & out, std::chrono::milliseconds timeout,
  std::chrono::milliseconds retry_period, const std::string & cycle_name) const
{
  const auto start = std::chrono::steady_clock::now();
  std::string last_error = "unknown TF error";
  std::optional<double> stale_age;
  while (std::chrono::steady_clock::now() - start < timeout) {
    if (cancelled()) {
      RCLCPP_WARN(node_.get_logger(), "[%s] canceled while waiting for TF", cycle_name.c_str());
      return false;
    }
    try {
      out = lookup(reference_frame, frame);
      if (isFresh(out)) {
        return true;
      }
      stale_age = (node_.get_clock()->now() - rclcpp::Time(out.header.stamp)).seconds();
    } catch (const tf2::TransformException & ex) {
      last_error = ex.what();
    }
    if (!sleep(retry_period)) {
      return false;
    }
  }
  if (stale_age) {
    RCLCPP_ERROR_STREAM(
      node_.get_logger(),
      "[" << cycle_name << "] Tag " << frame << " vista pela ultima vez ha " << *stale_age
          << " s (max " << max_tag_age_s_ << " s) — a camera NAO esta vendo a tag agora"
          << (*stale_age < 0.0 ? " (idade NEGATIVA: carimbo da camera adiantado)." : "."));
  } else {
    RCLCPP_ERROR_STREAM(
      node_.get_logger(),
      "[" << cycle_name << "] Timed out waiting TF " << reference_frame << " <- " << frame
          << " after " << timeout.count() << " ms. Last error: " << last_error);
  }
  return false;
}

bool TagPerception::sampleMedian(
  const std::string & reference_frame, const std::string & frame,
  geometry_msgs::msg::TransformStamped & out, std::chrono::milliseconds timeout,
  std::chrono::milliseconds dwell, const std::optional<rclcpp::Time> & not_before,
  std::size_t min_samples, double max_spread_m, const std::string & cycle_name) const
{
  // 2026-09-14: o alvo da pilha saia de UMA leitura; o ruido daquele quadro ia
  // direto para a descida. Junta leituras distintas (por carimbo) vistas depois
  // de o braco parar (`not_before`), tira a mediana por componente e recusa
  // dispersao alta (tag vista mal).
  std::vector<geometry_msgs::msg::TransformStamped> samples;
  rclcpp::Time last_stamp(0, 0, node_.get_clock()->get_clock_type());
  // `timeout` e' a espera ate' a tag APARECER; `dwell` comeca na 1a leitura valida.
  const auto hard_deadline = std::chrono::steady_clock::now() + timeout;
  std::optional<std::chrono::steady_clock::time_point> collect_until;
  while (std::chrono::steady_clock::now() < hard_deadline) {
    if (cancelled()) {
      RCLCPP_WARN(
        node_.get_logger(), "[%s] cancelado durante a amostragem da tag", cycle_name.c_str());
      return false;
    }
    try {
      const auto tf = lookup(reference_frame, frame);
      const rclcpp::Time stamp(tf.header.stamp);
      const bool nova = samples.empty() || stamp > last_stamp;
      const bool pos_parada = !not_before || stamp >= *not_before;
      if (nova && isFresh(tf) && pos_parada) {
        samples.push_back(tf);
        last_stamp = stamp;
        if (!collect_until) {
          collect_until = std::chrono::steady_clock::now() + dwell;
        }
      }
    } catch (const tf2::TransformException &) {
    }
    if (collect_until && std::chrono::steady_clock::now() >= *collect_until) {
      break;
    }
    if (!sleep(std::chrono::milliseconds(30))) {
      return false;
    }
  }
  if (samples.size() < min_samples) {
    RCLCPP_WARN(
      node_.get_logger(),
      "[%s] so %zu leitura(s) distinta(s) de %s em %ld ms de janela (minimo %zu) — medida nao "
      "confiavel.", cycle_name.c_str(), samples.size(), frame.c_str(),
      static_cast<long>(dwell.count()), min_samples);
    return false;
  }

  const auto median = [](std::vector<double> v) {
      std::sort(v.begin(), v.end());
      const std::size_t n = v.size();
      return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    };
  std::vector<double> xs, ys, zs, yaws;
  for (const auto & tf : samples) {
    xs.push_back(tf.transform.translation.x);
    ys.push_back(tf.transform.translation.y);
    zs.push_back(tf.transform.translation.z);
    yaws.push_back(yaw(tf));
  }
  const double mx = median(xs), my = median(ys), mz = median(zs);
  double spread_xy = 0.0, spread_z = 0.0;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    spread_xy = std::max(spread_xy, std::hypot(xs[i] - mx, ys[i] - my));
    spread_z = std::max(spread_z, std::abs(zs[i] - mz));
  }
  if (max_spread_m > 0.0 && std::max(spread_xy, spread_z) > max_spread_m) {
    RCLCPP_WARN(
      node_.get_logger(),
      "[%s] %s com dispersao alta (xy %.1f mm, z %.1f mm > %.1f mm) em %zu leituras — a camera "
      "esta vendo a tag mal.", cycle_name.c_str(), frame.c_str(), spread_xy * 1000.0,
      spread_z * 1000.0, max_spread_m * 1000.0, samples.size());
    return false;
  }
  // Yaw: mediana desembrulhada em torno da 1a leitura (+179/-179 graus); a
  // rotacao devolvida e' a da leitura mais perto dela (medoide).
  const double yaw_ref = yaws.front();
  std::vector<double> unwrapped;
  for (const double y : yaws) {
    unwrapped.push_back(std::remainder(y - yaw_ref, 2.0 * M_PI));
  }
  const double yaw_med = yaw_ref + median(unwrapped);
  std::size_t medoid = 0;
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < yaws.size(); ++i) {
    const double d = std::abs(yaw_ref + unwrapped[i] - yaw_med);
    if (d < best) {
      best = d;
      medoid = i;
    }
  }
  out = samples[medoid];
  out.transform.translation.x = mx;
  out.transform.translation.y = my;
  out.transform.translation.z = mz;
  RCLCPP_INFO(
    node_.get_logger(),
    "[%s] %s por MEDIANA de %zu leituras: [%.4f %.4f %.4f] yaw=%.3f (dispersao xy %.1f mm, "
    "z %.1f mm)", cycle_name.c_str(), frame.c_str(), samples.size(), mx, my, mz, yaw_med,
    spread_xy * 1000.0, spread_z * 1000.0);
  return true;
}

void TagPerception::waitForCameraStream(const std::string & cycle_name) const
{
  if (warmup_timeout_s_ <= 0.0 || node_.count_publishers(camera_info_topic_) == 0) {
    return;
  }
  const auto now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto last_ns = camera_info_last_ns_.load(std::memory_order_relaxed);
  constexpr std::int64_t kFreshNs = 500'000'000;  // 0,5 s
  if (last_ns != 0 && (now_ns - last_ns) < kFreshNs) {
    return;
  }
  const auto baseline = camera_info_count_.load(std::memory_order_relaxed);
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(warmup_timeout_s_));
  while (std::chrono::steady_clock::now() < deadline) {
    if (cancelled()) {
      return;
    }
    if (camera_info_count_.load(std::memory_order_relaxed) >= baseline + 2) {
      RCLCPP_INFO(
        node_.get_logger(), "[%s] camera voltou a streamar em %.1fs", cycle_name.c_str(),
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
      return;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }
  RCLCPP_WARN(
    node_.get_logger(), "[%s] camera nao entregou frame em %.1fs (%s) — seguindo assim mesmo.",
    cycle_name.c_str(), warmup_timeout_s_, camera_info_topic_.c_str());
}

double TagPerception::yaw(const geometry_msgs::msg::TransformStamped & tf)
{
  return projectedFrameYaw(
    Eigen::Quaterniond(
      tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y,
      tf.transform.rotation.z).toRotationMatrix());
}

Eigen::Vector3d TagPerception::position(const geometry_msgs::msg::TransformStamped & tf)
{
  return Eigen::Vector3d(
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
}

}  // namespace manip_task_execution
