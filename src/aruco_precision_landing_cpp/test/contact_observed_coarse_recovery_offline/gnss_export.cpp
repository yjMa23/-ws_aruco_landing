// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "moving_deck_sim/gnss_sensor_model.hpp"
#include "aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp"

/**
 * @brief 原GNSS模型的sensor-only exporter；GT只能在此生成带噪测量，不进入controller。
 * @param argv 唯一输出CSV路径，已存在或I/O错误时拒绝；输出含原sample/release时间。
 * @return 完整五development profile/30s导出返回0，非法参数或异常返回非0。
 */
int main(int argc,char ** argv)
{
  using namespace aruco_precision_landing_cpp;
  if (argc!=2 || std::filesystem::exists(argv[1])) {return 2;}
  std::ofstream out(argv[1]);out.exceptions(std::ios::badbit|std::ios::failbit);out << std::setprecision(17);
  out << "scene,sample_s,release_s,latitude_deg,longitude_deg,altitude_m,ve,vn,vu\n";
  for (int scene=0;scene<5;++scene) {
    moving_deck_sim::GnssSensorModel sensor(moving_deck_sim::GnssSensorParameters{});
    const auto cfg=TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(scene));
    for (int tick=0;tick<=600;++tick) {
      const double t=tick*.05;
      const auto truth=TerminalSyntheticDeckTrajectory::generate(cfg.deck,t,1,1000.,"sensor_only").nodes.front();
      moving_deck_sim::DeckStateSample sample;sample.timestamp_ns=1000000000000LL+50000000LL*tick;
      sample.position_enu_m={truth.position_ned_m.y(),truth.position_ned_m.x(),-truth.position_ned_m.z()};
      sample.velocity_enu_mps={truth.velocity_ned_mps.y(),truth.velocity_ned_mps.x(),-truth.velocity_ned_mps.z()};
      for (const auto & r:sensor.update(sample)) {
        out << scene << ',' << r.sample_timestamp_ns/1e9 << ',' << r.release_timestamp_ns/1e9
          << ',' << r.latitude_deg << ',' << r.longitude_deg << ',' << r.altitude_m;
        for (const double v:r.velocity_enu_mps) {out << ',' << v;}out << '\n';
      }
    }
  }
}
