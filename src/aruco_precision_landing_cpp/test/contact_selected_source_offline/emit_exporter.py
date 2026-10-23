"""Reuse the exact original CSV/raw exporter, adding a separately labeled qualified packet."""
from pathlib import Path
import hashlib,json,sys
root=Path(__file__).resolve().parent;original=root.parent/'contact_singer_process_noise_calibration_offline/process_noise_source_export.cpp'
output=Path(sys.argv[1]);output.mkdir(parents=True,exist_ok=True)
text=original.read_text();patches=[]
def replace(before,after):
 global text
 if text.count(before)!=1:raise ValueError('exporter anchor mismatch: '+before)
 text=text.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "process_noise_source.hpp"','#include "qualified_source.hpp"\n#include "window_adapter.hpp"')
replace('namespace sp = aruco_precision_landing_cpp::singer_process_noise_calibration_offline;',
 'namespace sp = aruco_precision_landing_cpp::selected_qualified_source;')
replace('    auto timing = fresh(directory / "timing.csv");','''    auto timing = fresh(directory / "timing.csv");
    auto qualified_meta = fresh(directory / "qualification.csv");
    auto qualified_points = fresh(directory / "qualified_points.bin", true);
    qualified_points << "SELECTED_QUALIFIED_POINTS_V1\\n";
    qualified_meta << "episode,tick,raw_H,qualified_H,accepted,reason,guard_status,points\\n";''')
replace('      const auto frame = producer->next(sample);','''      const auto qualified = producer->next(sample); const auto & frame = qualified.raw;
      auto parameters = TerminalNominalModel::synthetic_development_parameters();
      TerminalNominalState state; state.position_com_ned_m.z() = -5.;
      TerminalNominalControl previous; previous.collective_thrust_n = parameters.mass_kg * parameters.gravity_mps2;
      const auto input = sp::forecast(qualified, state, previous, parameters, 1);
      ContactPredictionGuard guard(epoch, ContactPredictionClock::kSynthetic, ContactPredictionPurpose::kOfflineSimulationJoint, sp::kProof);
      const auto guard_status = guard.ingest(input.forecast.packet, sample.origin);
      if (qualified.packet.accepted && guard_status != ContactPredictionStatus::kAccepted) {throw std::runtime_error("qualified source rejected");}
      const std::array<std::uint32_t,2> qh{unsigned(sample.tick), unsigned(qualified.packet.dense.size())};
      qualified_points.write(reinterpret_cast<const char *>(qh.data()), sizeof(qh));
      for (const auto & point : qualified.packet.dense) {
        const auto & m = point.mean; const auto & b = point.error;
        const std::array<double,24> values{m.tau,m.p.x(),m.p.y(),m.p.z(),m.v.x(),m.v.y(),m.v.z(),m.a.x(),m.a.y(),m.a.z(),
          m.q.w(),m.q.x(),m.q.y(),m.q.z(),m.w.x(),m.w.y(),m.w.z(),m.alpha.x(),m.alpha.y(),m.alpha.z(),b.p,b.v,b.r,b.w};
        qualified_points.write(reinterpret_cast<const char *>(values.data()), sizeof(values));
      }
      qualified_meta << episode << ',' << sample.tick << ",0," << qualified.packet.trusted_horizon << ',' << qualified.packet.accepted
        << ',' << qualified.packet.reason << ',' << int(guard_status) << ',' << qh[1] << '\\n';''')
replace('    coarse.close(); dense.close(); metadata.close(); timing.close();',
 '    coarse.close(); dense.close(); metadata.close(); timing.close(); qualified_meta.close(); qualified_points.close();')
(output/'qualified_export.cpp').write_text(text)
(output/'export_generation.json').write_text(json.dumps(dict(original_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),
 generated_sha256=hashlib.sha256(text.encode()).hexdigest(),patches=patches),indent=2)+'\n')
