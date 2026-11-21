// carto_offline: roda o Cartographer (biblioteca core, a mesma do
// cartographer_ros) sobre dados gravados do FSDS, sem ROS.
//
// Reproduz o que o cartographer_node faz com o nosso .lua:
//   - tracking_frame = base_link; nuvem no lidar_link -> base_link pela TF
//     estatica (x=lidar_x, z=lidar_z); todos os pontos com tempo 0
//     (PointCloud2 sem campo "time"), origem = posicao do LiDAR
//   - odometria (pose de base_link no odom) como sensor ODOMETRY
//
// Uso: carto_offline <config_dir> <config.lua> <odom.csv> <clouds.bin> <out_prefix> [lidar_x lidar_z]
//   odom.csv  : t,x,y,yaw            (t em segundos, epoch)
//   clouds.bin: repetido [f64 t][i32 n][n x 3 f32 xyz no frame do LiDAR]
// Saidas: <out>_local.csv  (t, pose local e pose global "ao vivo" por scan)
//         <out>_final.csv  (t, pose global de cada no apos a otimizacao final)
//         <out>_constraints.txt
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>
#include <thread>
#include <cstdlib>

#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/time.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/mapping/trajectory_builder_interface.h"
#include "cartographer/sensor/odometry_data.h"
#include "cartographer/sensor/imu_data.h"
#include "cartographer/sensor/timed_point_cloud_data.h"
#include "cartographer/transform/rigid_transform.h"

namespace carto = ::cartographer;
using SensorId = carto::mapping::TrajectoryBuilderInterface::SensorId;

// igual ao cartographer_ros::FromRos
carto::common::Time FromSec(double t) {
  const int64_t kUts = 719162ll * 24ll * 60ll * 60ll;  // kUtsEpochOffsetFromUnixEpochInSeconds
  int64_t sec = static_cast<int64_t>(std::floor(t));
  int64_t nsec = static_cast<int64_t>(std::llround((t - sec) * 1e9));
  return carto::common::FromUniversal((sec + kUts) * 10000000ll + (nsec + 50) / 100);
}
double ToSec(carto::common::Time t) {
  const int64_t kUts = 719162ll * 24ll * 60ll * 60ll;
  return carto::common::ToUniversal(t) * 1e-7 - kUts;
}
double Yaw(const carto::transform::Rigid3d& p) {
  return carto::transform::GetYaw(p);
}

struct Odom { double t, x, y, yaw; };
struct Cloud { double t; std::vector<float> xyz; };

int main(int argc, char** argv) {
  if (argc < 6) {
    std::cerr << "uso: carto_offline <config_dir> <config.lua> <odom.csv> <clouds.bin> <out_prefix> [lidar_x lidar_z] [no_odom]\n";
    return 1;
  }
  const std::string cfg_dir = argv[1], cfg = argv[2], odom_path = argv[3],
                    cloud_path = argv[4], out = argv[5];
  const double lidar_x = argc > 6 ? std::stod(argv[6]) : 0.45;
  const double lidar_z = argc > 7 ? std::stod(argv[7]) : 0.55;
  const bool use_odom = !(argc > 8 && std::string(argv[8]) == "no_odom");
  const std::string imu_path = argc > 9 ? argv[9] : "";

  auto resolver = std::make_unique<carto::common::ConfigurationFileResolver>(
      std::vector<std::string>{cfg_dir});
  const std::string code = resolver->GetFileContentOrDie(cfg);
  auto dict = carto::common::LuaParameterDictionary::NonReferenceCounted(code, std::move(resolver));
  auto mb_opts = carto::mapping::CreateMapBuilderOptions(dict->GetDictionary("map_builder").get());
  auto tb_opts = carto::mapping::CreateTrajectoryBuilderOptions(dict->GetDictionary("trajectory_builder").get());

  // dados
  std::vector<Odom> odom;
  {
    std::ifstream f(odom_path);
    std::string line;
    while (std::getline(f, line)) {
      Odom o; char c;
      std::istringstream ss(line);
      if (ss >> o.t >> c >> o.x >> c >> o.y >> c >> o.yaw) odom.push_back(o);
    }
  }
  struct Imu { double t, ax, ay, az, gx, gy, gz; };
  std::vector<Imu> imus;
  if (!imu_path.empty()) {
    std::ifstream f(imu_path);
    std::string line;
    while (std::getline(f, line)) {
      Imu u; char c;
      std::istringstream ss(line);
      if (ss >> u.t >> c >> u.ax >> c >> u.ay >> c >> u.az >> c >> u.gx >> c >> u.gy >> c >> u.gz) imus.push_back(u);
    }
  }
  std::vector<Cloud> clouds;
  {
    std::ifstream f(cloud_path, std::ios::binary);
    while (true) {
      Cloud c; int32_t n;
      if (!f.read(reinterpret_cast<char*>(&c.t), 8)) break;
      if (!f.read(reinterpret_cast<char*>(&n), 4)) break;
      c.xyz.resize(3 * n);
      if (!f.read(reinterpret_cast<char*>(c.xyz.data()), 12ll * n)) break;
      clouds.push_back(std::move(c));
    }
  }
  std::cerr << "odom: " << odom.size() << "  nuvens: " << clouds.size() << "\n";

  auto map_builder = carto::mapping::CreateMapBuilder(mb_opts);
  std::mutex mu;
  std::ofstream flocal(out + "_local.csv");
  flocal << "t,lx,ly,lyaw,gx,gy,gyaw,inserted\n";
  int traj_id = -1;
  carto::mapping::MapBuilderInterface* mbp = map_builder.get();

  std::set<SensorId> sensors{{SensorId::SensorType::RANGE, "points2"}};
  if (use_odom) sensors.insert({SensorId::SensorType::ODOMETRY, "odom"});
  if (!imus.empty()) sensors.insert({SensorId::SensorType::IMU, "imu"});
  traj_id = map_builder->AddTrajectoryBuilder(
      sensors, tb_opts,
      [&](int id, carto::common::Time time, carto::transform::Rigid3d local_pose,
          carto::sensor::RangeData, std::unique_ptr<const carto::mapping::TrajectoryBuilderInterface::InsertionResult> ins) {
        std::lock_guard<std::mutex> l(mu);
        auto g = mbp->pose_graph()->GetLocalToGlobalTransform(id) * local_pose;
        char buf[256];
        std::snprintf(buf, sizeof buf, "%.4f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%d\n", ToSec(time),
                      local_pose.translation().x(), local_pose.translation().y(), Yaw(local_pose),
                      g.translation().x(), g.translation().y(), Yaw(g), ins ? 1 : 0);
        flocal << buf;
      });
  auto* tb = map_builder->GetTrajectoryBuilder(traj_id);

  const Eigen::Vector3f origin(lidar_x, 0.f, lidar_z);
  size_t io = 0, ic = 0, ii = 0;
  // RTF=<fator> no ambiente: reproduz no ritmo real (1 = tempo real). Sem RTF = o mais rapido possivel.
  const char* rtf_env = std::getenv("RTF");
  const double rtf = rtf_env ? std::atof(rtf_env) : 0.0;
  const double t_first = clouds.empty() ? 0.0 : clouds.front().t;
  const auto wall0 = std::chrono::steady_clock::now();
  auto pace = [&](double t) {
    if (rtf <= 0) return;
    const auto due = wall0 + std::chrono::duration<double>((t - t_first) / rtf);
    std::this_thread::sleep_until(due);
  };
  while (io < odom.size() || ic < clouds.size()) {
    if (ii < imus.size()) {
      const double tn = std::min(io < odom.size() && use_odom ? odom[io].t : 1e300,
                                 ic < clouds.size() ? clouds[ic].t : 1e300);
      if (imus[ii].t <= tn) {
        const auto& u = imus[ii++];
        tb->AddSensorData("imu", carto::sensor::ImuData{FromSec(u.t), Eigen::Vector3d(u.ax, u.ay, u.az),
                                                        Eigen::Vector3d(u.gx, u.gy, u.gz)});
        continue;
      }
    }
    const bool take_odom = use_odom && io < odom.size() && (ic >= clouds.size() || odom[io].t <= clouds[ic].t);
    if (!use_odom && ic >= clouds.size()) break;
    if (take_odom) {
      const auto& o = odom[io++];
      carto::sensor::OdometryData d{FromSec(o.t), carto::transform::Rigid3d(
          Eigen::Vector3d(o.x, o.y, 0.), carto::transform::RollPitchYaw(0., 0., o.yaw))};
      tb->AddSensorData("odom", d);
    } else if (ic < clouds.size()) {
      const auto& c = clouds[ic++];
      pace(c.t);
      carto::sensor::TimedPointCloud pts;
      const size_t n = c.xyz.size() / 3;
      pts.reserve(n);
      for (size_t i = 0; i < n; ++i) {
        carto::sensor::TimedRangefinderPoint p;
        p.position = Eigen::Vector3f(c.xyz[3 * i] + lidar_x, c.xyz[3 * i + 1], c.xyz[3 * i + 2] + lidar_z);
        p.time = 0.f;
        pts.push_back(p);
      }
      carto::sensor::TimedPointCloudData d{FromSec(c.t), origin, pts, {}};
      tb->AddSensorData("points2", d);
    } else {
      break;
    }
  }
  map_builder->FinishTrajectory(traj_id);
  map_builder->pose_graph()->RunFinalOptimization();

  std::ofstream ffin(out + "_final.csv");
  ffin << "t,x,y,yaw\n";
  auto nodes = map_builder->pose_graph()->GetTrajectoryNodePoses();
  for (const auto& kv : nodes.trajectory(traj_id)) {
    const auto& p = kv.data.global_pose;
    char buf[160];
    std::snprintf(buf, sizeof buf, "%.4f,%.4f,%.4f,%.5f\n", ToSec(kv.data.constant_pose_data->time),
                  p.translation().x(), p.translation().y(), Yaw(p));
    ffin << buf;
  }
  int intra = 0, inter = 0;
  for (const auto& c : map_builder->pose_graph()->constraints()) {
    if (c.tag == carto::mapping::PoseGraphInterface::Constraint::INTRA_SUBMAP) ++intra;
    else if (c.submap_id.trajectory_id == c.node_id.trajectory_id) ++inter;
  }
  std::ofstream fc(out + "_constraints.txt");
  fc << "intra " << intra << "\ninter " << inter << "\n";
  std::cerr << "constraints intra=" << intra << " inter=" << inter << "\n";
  return 0;
}
