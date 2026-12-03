// Le docking.yaml, service_areas.yaml e ws_table_mapping.yaml da pasta do
// mapa: ver mission_map_config.hpp.
#include "manip_bt/mission_map_config.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <regex>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;

namespace manip_bt
{

namespace
{

// ST = area de empilhamento (stacking area) do formato 2026.
const std::regex kDockIdPattern(
  "^(START|FINISH|WS[0-9]+|SH[0-9]+|PP[0-9]+|RT[0-9]+|ST[0-9]+)$");

// LoadFile com o NOME do arquivo no erro (o ParserException do yaml-cpp so
// diz linha/coluna e o operador nao saberia qual dos 3 YAMLs esta quebrado).
YAML::Node loadYamlOrThrow(const std::filesystem::path & path)
{
  try {
    return YAML::LoadFile(path.string());
  } catch (const std::exception & ex) {
    throw std::runtime_error("Erro lendo " + path.string() + ": " + ex.what());
  }
}

}  // namespace

MissionMapConfig::MissionMapConfig(const std::string & map_folder)
{
  const fs::path folder(map_folder);
  if (!fs::exists(folder)) {
    throw std::runtime_error("Pasta do mapa nao existe: " + map_folder);
  }
  const fs::path docking_path = folder / "docking.yaml";
  if (!fs::exists(docking_path)) {
    throw std::runtime_error("docking.yaml nao encontrado em: " + map_folder);
  }

  map_folder_ = fs::absolute(folder).string();
  map_name_ = folder.filename().string();
  map_dir_ = fs::absolute(folder).parent_path().string();

  const YAML::Node docking = loadYamlOrThrow(docking_path);
  const YAML::Node docks = docking["docks"];
  if (!docks || !docks.IsMap()) {
    throw std::runtime_error("docking.yaml sem a chave 'docks': " + docking_path.string());
  }

  // dock_plugins: staging offsets por type (2026-08-18) — o fluxo novo do
  // GoToWS navega ate a staging por conta propria.
  struct StagingOffsets
  {
    double x{-0.45};
    double yaw{0.0};
  };
  std::unordered_map<std::string, StagingOffsets> staging_by_type;
  const YAML::Node plugins = docking["dock_plugins"];
  if (plugins && plugins.IsMap()) {
    for (const auto & entry : plugins) {
      StagingOffsets off;
      off.x = entry.second["staging_x_offset"].as<double>(-0.45);
      off.yaw = entry.second["staging_yaw_offset"].as<double>(0.0);
      staging_by_type[entry.first.as<std::string>()] = off;
    }
  }

  for (const auto & entry : docks) {
    const std::string dock_id = entry.first.as<std::string>();
    const YAML::Node data = entry.second;
    DockInfo info;
    info.type = data["type"].as<std::string>("");
    const YAML::Node pose = data["pose"];
    if (pose && pose.IsSequence() && pose.size() >= 3) {
      info.x = pose[0].as<double>(0.0);
      info.y = pose[1].as<double>(0.0);
      info.yaw = pose[2].as<double>(0.0);
    }
    info.pose_is_placeholder =
      std::abs(info.x) < 1e-9 && std::abs(info.y) < 1e-9 && std::abs(info.yaw) < 1e-9;
    const auto staging_it = staging_by_type.find(info.type);
    if (staging_it != staging_by_type.end()) {
      info.staging_x_offset = staging_it->second.x;
      info.staging_yaw_offset = staging_it->second.yaw;
      info.staging_from_yaml = true;
    }
    docks_[dock_id] = info;
  }

  const fs::path service_path = folder / "service_areas.yaml";
  if (fs::exists(service_path)) {
    const YAML::Node service = loadYamlOrThrow(service_path);
    const YAML::Node areas = service["service_areas"];
    if (areas && areas.IsMap()) {
      for (const auto & entry : areas) {
        const std::string dock_id = entry.first.as<std::string>();
        const YAML::Node data = entry.second;
        if (data["docking"] && data["docking"]["use_docking"]) {
          use_docking_[dock_id] = data["docking"]["use_docking"].as<bool>(true);
        }
        if (data["manipulation_enabled"]) {
          manipulation_enabled_[dock_id] = data["manipulation_enabled"].as<bool>(true);
        }
      }
    }
  }

  const fs::path mapping_path = folder / "ws_table_mapping.yaml";
  ws_mapping_path_ = mapping_path.string();
  if (fs::exists(mapping_path)) {
    const YAML::Node mapping = loadYamlOrThrow(mapping_path);
    const YAML::Node ws_map = mapping["ws_to_dock_id"];
    if (ws_map && ws_map.IsMap()) {
      for (const auto & entry : ws_map) {
        ws_to_dock_id_[entry.first.as<std::string>()] = entry.second.as<std::string>();
      }
    }
    // 2026-10-19: paredes ao lado das mesas (rulebook 4.4: zona de manipulacao
    // comeca a 10 cm da parede). Lista ("[left, right]") ou string ("left").
    const YAML::Node walls = mapping["ws_walls"];
    if (walls && walls.IsMap()) {
      for (const auto & entry : walls) {
        std::vector<std::string> tokens;
        if (entry.second.IsSequence()) {
          for (const auto & t : entry.second) {
            tokens.push_back(t.as<std::string>(""));
          }
        } else if (entry.second.IsScalar()) {
          std::string raw = entry.second.as<std::string>("");
          std::string tok;
          for (const char c : raw + ",") {
            if (c == ',' || c == ';' || c == ' ') {
              if (!tok.empty()) {tokens.push_back(tok); tok.clear();}
            } else {
              tok += c;
            }
          }
        }
        bool left = false, right = false;
        for (std::string t : tokens) {
          std::transform(t.begin(), t.end(), t.begin(),
            [](unsigned char c) {return static_cast<char>(std::tolower(c));});
          if (t == "left" || t == "esquerda" || t == "l" || t == "e") {left = true;}
          else if (t == "right" || t == "direita" || t == "r" || t == "d") {right = true;}
          else if (t == "both" || t == "ambos" || t == "ambas") {left = right = true;}
          else if (t == "none" || t == "nenhuma" || t == "nenhum" || t.empty()) {}
          else {
            throw std::runtime_error(
                    "ws_walls." + entry.first.as<std::string>() + ": lado '" + t +
                    "' invalido em " + mapping_path.string() + " (use left/right)");
          }
        }
        std::string value;
        if (left) {value = "left";}
        if (right) {value += (value.empty() ? "" : ",") + std::string("right");}
        std::string key;
        try {
          key = normalizeDockId(entry.first.as<std::string>());
        } catch (const std::exception &) {
          key = entry.first.as<std::string>();
        }
        ws_walls_[key] = value;
      }
    }
  }

  // 2026-10-26: matriz de distancias entre docks (compute_dock_distances).
  // Opcional: sem ela o task_planner segue guloso.
  const fs::path distances_path = folder / "dock_distances.yaml";
  if (fs::exists(distances_path)) {
    const YAML::Node dist_root = loadYamlOrThrow(distances_path);
    const YAML::Node matrix = dist_root["distances_m"];
    if (!matrix || !matrix.IsMap()) {
      throw std::runtime_error(
              "dock_distances.yaml sem a chave 'distances_m': " + distances_path.string() +
              " - regere com: ros2 run caramelo_navigation compute_dock_distances --map-name " +
              map_name_);
    }
    for (const auto & row : matrix) {
      const std::string a = row.first.as<std::string>();
      if (!row.second || !row.second.IsMap()) {
        continue;
      }
      for (const auto & col : row.second) {
        const std::string b = col.first.as<std::string>();
        if (col.second && !col.second.IsNull()) {
          dock_distances_[a][b] = col.second.as<double>();
        }
      }
    }
    dock_distances_path_ = distances_path.string();
    dock_distances_method_ = dist_root["method"].as<std::string>("");
  }
}

std::optional<double> MissionMapConfig::dockDistance(
  const std::string & a, const std::string & b) const
{
  if (a == b) {
    return 0.0;
  }
  for (const auto & [x, y] : {std::pair{a, b}, std::pair{b, a}}) {
    const auto row = dock_distances_.find(x);
    if (row != dock_distances_.end()) {
      const auto it = row->second.find(y);
      if (it != row->second.end()) {
        return it->second;
      }
    }
  }
  // Fora da matriz (dock gravado depois de gerar o arquivo): reta entre as
  // poses reais, melhor que nada - o planejador avisa.
  const auto da = docks_.find(a);
  const auto db = docks_.find(b);
  if (da == docks_.end() || db == docks_.end() || da->second.pose_is_placeholder ||
    db->second.pose_is_placeholder)
  {
    return std::nullopt;
  }
  return std::hypot(da->second.x - db->second.x, da->second.y - db->second.y);
}

std::string MissionMapConfig::wallSidesForWs(const std::string & task_ws) const
{
  if (task_ws.empty()) {
    return "";
  }
  std::string key;
  try {
    key = normalizeDockId(task_ws);
  } catch (const std::exception &) {
    key = task_ws;
  }
  const auto it = ws_walls_.find(key);
  return it == ws_walls_.end() ? "" : it->second;
}

bool MissionMapConfig::hasDock(const std::string & dock_id) const
{
  return docks_.count(dock_id) > 0;
}

std::optional<MissionMapConfig::DockInfo> MissionMapConfig::dock(const std::string & dock_id) const
{
  const auto it = docks_.find(dock_id);
  if (it == docks_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<MissionMapConfig::DockInfo> MissionMapConfig::stagingPose(
  const std::string & dock_id) const
{
  const auto it = docks_.find(dock_id);
  if (it == docks_.end()) {
    return std::nullopt;
  }
  DockInfo staging = it->second;
  // Mesma conta do getStagingPose do SimpleNonChargingDock: desloca ao longo
  // do yaw do dock (offset negativo = para tras) e soma o yaw offset.
  staging.x = it->second.x + it->second.staging_x_offset * std::cos(it->second.yaw);
  staging.y = it->second.y + it->second.staging_x_offset * std::sin(it->second.yaw);
  staging.yaw = it->second.yaw + it->second.staging_yaw_offset;
  return staging;
}

std::string MissionMapConfig::dockType(const std::string & dock_id) const
{
  const auto it = docks_.find(dock_id);
  if (it != docks_.end() && !it->second.type.empty()) {
    return it->second.type;
  }
  return defaultDockType(dock_id);
}

bool MissionMapConfig::useDocking(const std::string & dock_id) const
{
  const auto it = use_docking_.find(dock_id);
  if (it != use_docking_.end()) {
    return it->second;
  }
  return dock_id != "START" && dock_id != "FINISH";
}

bool MissionMapConfig::manipulationEnabled(const std::string & dock_id) const
{
  const auto it = manipulation_enabled_.find(dock_id);
  if (it != manipulation_enabled_.end()) {
    return it->second;
  }
  return true;
}

std::string MissionMapConfig::dockIdForWs(const std::string & task_ws) const
{
  const auto it = ws_to_dock_id_.find(task_ws);
  if (it != ws_to_dock_id_.end()) {
    return normalizeDockId(it->second);
  }
  // Formato 2026: PP e ST vem SEM sufixo. Vale o UNICO candidato
  // "<ws>_<n>" / "<ws><n>" do ws_to_dock_id (PP -> PP_1); 2+ candidatos e'
  // ambiguidade (erro); 0 cai na normalizacao (WS_1 -> WS1), que para
  // "PP"/"ST" sozinhos falha com a dica do que acrescentar no mapping.
  std::vector<std::string> candidates;
  for (const auto & [key, _] : ws_to_dock_id_) {
    if (key.size() > task_ws.size() && key.compare(0, task_ws.size(), task_ws) == 0) {
      const char next = key[task_ws.size()];
      if (next == '_' || std::isdigit(static_cast<unsigned char>(next))) {
        candidates.push_back(key);
      }
    }
  }
  std::sort(candidates.begin(), candidates.end());
  if (candidates.size() == 1) {
    return normalizeDockId(ws_to_dock_id_.at(candidates.front()));
  }
  if (candidates.size() > 1) {
    std::string joined;
    for (const auto & c : candidates) {
      joined += (joined.empty() ? "" : ", ") + c;
    }
    throw std::runtime_error(
            "Estacao '" + task_ws + "' ambigua no ws_to_dock_id de " + ws_mapping_path_ +
            " (candidatos: " + joined + ") — use o nome completo na task ou acrescente a "
            "chave '" + task_ws + "'.");
  }
  try {
    return normalizeDockId(task_ws);
  } catch (const std::exception & ex) {
    throw std::runtime_error(
            std::string(ex.what()) + " Estacao '" + task_ws + "' sem entrada em ws_to_dock_id "
            "de " + ws_mapping_path_ + " — acrescente '" + task_ws + "_1: " + task_ws +
            "1' (e grave a pose do dock " + task_ws + "1 em docking.yaml/service_areas.yaml).");
  }
}

std::string MissionMapConfig::normalizeDockId(const std::string & dock_id)
{
  std::string out;
  out.reserve(dock_id.size());
  for (const char c : dock_id) {
    if (c == '_' || std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }
    out += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  if (!std::regex_match(out, kDockIdPattern)) {
    throw std::runtime_error(
            "Estacao invalida '" + dock_id +
            "'. Use a nomenclatura do rulebook: WS1, WS2, SH1, PP1, RT1, ST1, START ou FINISH.");
  }
  return out;
}

std::string MissionMapConfig::defaultDockType(const std::string & dock_id)
{
  if (dock_id.rfind("SH", 0) == 0) {
    return "caramelo_shelf_front_dock";
  }
  if (dock_id.rfind("PP", 0) == 0 || dock_id.rfind("RT", 0) == 0) {
    return "caramelo_precision_front_dock";
  }
  return "caramelo_front_dock";
}

std::string MissionMapConfig::resolveMapFolder(const std::string & map_name)
{
  if (map_name.empty()) {
    return "";
  }
  std::vector<fs::path> roots;
  if (const char * env_dir = std::getenv("CARAMELO_MAPS_DIR")) {
    roots.emplace_back(env_dir);
  }
  try {
    const fs::path share(ament_index_cpp::get_package_share_directory("caramelo_mapping"));
    // Truque install->src (mesma ideia do resolve_map_folder Python): o YAML
    // editavel mora no src, o share instalado e' fallback.
    for (fs::path parent = share.parent_path(); !parent.empty();
      parent = parent.parent_path())
    {
      if (parent.filename() == "install") {
        roots.emplace_back(parent.parent_path() / "src" / "caramelo_mapping" / "maps");
        break;
      }
    }
    roots.emplace_back(share / "maps");
  } catch (const std::exception &) {
    // caramelo_mapping fora do ambiente: segue so' com CARAMELO_MAPS_DIR.
  }
  for (const auto & root : roots) {
    const fs::path candidate = root / map_name;
    if (fs::exists(candidate / "map.yaml") || fs::exists(candidate / "docking.yaml")) {
      return fs::absolute(candidate).string();
    }
  }
  return "";
}

}  // namespace manip_bt
