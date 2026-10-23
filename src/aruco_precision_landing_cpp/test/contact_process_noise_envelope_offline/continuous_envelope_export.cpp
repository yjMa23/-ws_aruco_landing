// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "continuous_envelope.hpp"
namespace pe = aruco_precision_landing_cpp::process_noise_envelope;
namespace ss = aruco_precision_landing_cpp::singer_source;
namespace op = observed_prediction_offline;
namespace
{
std::vector<std::string> fields(const std::string & line)
{
  std::istringstream stream(line); std::vector<std::string> out; std::string value;
  while (std::getline(stream,value,',')) {out.push_back(value);} return out;
}
std::ofstream fresh(const std::filesystem::path & p)
{
  if (std::filesystem::exists(p)) {throw std::runtime_error("refuse existing output");}
  std::ofstream f(p,std::ios::binary); f.exceptions(std::ios::badbit|std::ios::failbit);
  f << std::setprecision(17); return f;
}
op::Mean read_mean(std::istream & in)
{
  std::array<double,20> a{}; in.read(reinterpret_cast<char *>(a.data()),sizeof(a));
  if (!in) {throw std::runtime_error("truncated coarse mean");}
  op::Mean m; m.tau=a[0]; m.p={a[1],a[2],a[3]}; m.v={a[4],a[5],a[6]};
  m.a={a[7],a[8],a[9]}; m.q={a[10],a[11],a[12],a[13]};
  m.w={a[14],a[15],a[16]}; m.alpha={a[17],a[18],a[19]}; return m;
}
void point(std::ostream & out,const op::Mean & m,const op::Bounds & b)
{
  const std::array<double,24> a{m.tau,m.p.x(),m.p.y(),m.p.z(),m.v.x(),m.v.y(),m.v.z(),
    m.a.x(),m.a.y(),m.a.z(),m.q.w(),m.q.x(),m.q.y(),m.q.z(),m.w.x(),m.w.y(),m.w.z(),
    m.alpha.x(),m.alpha.y(),m.alpha.z(),b.p,b.v,b.r,b.w};
  out.write(reinterpret_cast<const char *>(a.data()),sizeof(a));
}
}
int main(int argc,char ** argv)
{
  try {
    if (argc!=7 || std::string(argv[1])!="--coarse" || std::string(argv[3])!="--meta" || std::string(argv[5])!="--output") {
      throw std::runtime_error("--coarse BIN --meta CSV --output NEW_DIR");
    }
    static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
    const std::uint16_t endian=1;
    if (*reinterpret_cast<const unsigned char *>(&endian)!=1) {throw std::runtime_error("little endian required");}
    std::ifstream coarse(argv[2],std::ios::binary),meta(argv[4]); std::string line;
    if (!std::getline(coarse,line) || line!="SINGER_COARSE_V1") {throw std::runtime_error("coarse schema");}
    if (!std::getline(meta,line) || line!="episode,split,scene,seed,epoch,tick,time,status,valid,age,accepted_count,supported,H,scope") {
      throw std::runtime_error("meta schema");
    }
    const std::filesystem::path root(argv[6]);
    if (!std::filesystem::create_directory(root)) {throw std::runtime_error("new output directory required");}
    const std::array<std::string,5> scenes{"static","constant","heave","rollpitch","combined"};
    std::ofstream points,margins,frames,timing;
    unsigned count=0,conditional=0; std::size_t total_points=0;
    while (true) {
      const auto start=std::chrono::steady_clock::now(); if (!std::getline(meta,line)) {break;}
      const auto row=fields(line); if (row.size()!=14 || count>=3005) {throw std::runtime_error("complete development metadata required");}
      const unsigned scene=count/601,tick=count%601;
      const unsigned seed=1100000000+scene*100000+1;
      if (row[0]!="controller_development_"+scenes[scene]+"_"+std::to_string(seed) || row[1]!="development" ||
        row[2]!=scenes[scene] || std::stoul(row[3])!=seed || std::stoul(row[4])!=scene+1 ||
        std::stoul(row[5])!=tick || std::stod(row[6])!=1000.+tick*.05 || row[12]!="0" || row[13]!="NOT_CALIBRATED") {
        throw std::runtime_error("original development identity/clock changed");
      }
      if (tick==0) {
        points.close(); margins.close(); frames.close(); timing.close();
        const auto dir=root/scenes[scene]; std::filesystem::create_directory(dir);
        points=fresh(dir/"points.bin"); margins=fresh(dir/"motion_margins.bin");
        frames=fresh(dir/"frames.csv"); timing=fresh(dir/"timing.csv");
        points << "PROCESS_NOISE_CONDITIONAL_POINTS_V1\n"; margins << "PROCESS_NOISE_CELL_MARGINS_V1\n";
        frames << "tick,valid,supported,conditional_domain,H,reason,points,cells\n";
        timing << "frame,tick,input_read_parse_s,envelope_s,through_output_s,through_cost_record_s\n";
      }
      std::array<std::uint32_t,2> h{}; coarse.read(reinterpret_cast<char *>(h.data()),sizeof(h));
      if (!coarse || h[0]!=tick || (h[1]!=0 && h[1]!=21)) {throw std::runtime_error("coarse/meta identity changed");}
      ss::Frame frame; frame.status=std::stoi(row[7]); frame.valid=std::stoi(row[8]); frame.age=std::stod(row[9]);
      frame.accepted_count=std::stoi(row[10]); frame.supported=std::stoi(row[11]);
      if (frame.valid!=(h[1]==21)) {throw std::runtime_error("invalid coarse count");}
      for (unsigned j=0;j<h[1];++j) {frame.coarse.push_back(read_mean(coarse));}
      const auto parsed=std::chrono::steady_clock::now(); const auto envelope=pe::build(frame);
      const auto built=std::chrono::steady_clock::now();
      const unsigned n=envelope.anchors.empty()?0:401;
      const std::array<std::uint32_t,2> header{tick,n};
      points.write(reinterpret_cast<const char *>(header.data()),sizeof(header));
      for (const auto & anchor:envelope.anchors) {point(points,anchor.mean,anchor.error);}
      if (n) {
        for (int k=0;k<200;++k) {
          point(points,pe::cell_flow(frame.coarse,k,.0025),
            pe::conditional_bounds(frame.coarse,k,pe::kBounds[k],pe::kBounds[k+1],.0025));
        }
      }
      const std::array<std::uint32_t,2> mh{tick,static_cast<unsigned>(envelope.motion_margins.size())};
      margins.write(reinterpret_cast<const char *>(mh.data()),sizeof(mh));
      for (const auto & m:envelope.motion_margins) {margins.write(reinterpret_cast<const char *>(m.data()),sizeof(m));}
      frames << tick << ',' << frame.valid << ',' << frame.supported << ',' << envelope.conditional_domain_pass << ",0," << envelope.reason << ',' << n << ',' << mh[1] << '\n';
      const auto seconds=[&](auto t){return std::chrono::duration<double>(t-start).count();};
      timing << count << ',' << tick << ',' << seconds(parsed) << ',' << std::chrono::duration<double>(built-parsed).count() << ',' << seconds(std::chrono::steady_clock::now());
      timing << ',' << seconds(std::chrono::steady_clock::now()) << '\n';
      ++count; conditional+=envelope.conditional_domain_pass; total_points+=n;
    }
    if (count!=3005 || coarse.peek()!=EOF) {throw std::runtime_error("incomplete or trailing full development source");}
    points.close(); margins.close(); frames.close(); timing.close();
    auto summary=fresh(root/"summary.json");
    summary << "{\"frames\":" << count << ",\"conditional_domain\":" << conditional << ",\"points\":" << total_points
            << ",\"H\":0,\"scope\":\"CONDITIONAL_MATH_ONLY_UNREGISTERED\",\"controller_or_plant\":false}\n";
    return 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n'; return 1;}
}
