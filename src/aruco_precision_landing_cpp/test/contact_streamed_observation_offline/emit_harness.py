"""Insert actual raw-observation processing before the parent decision timing boundary."""
from pathlib import Path
import hashlib,json,sys
original=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(parents=True,exist_ok=True)
code=original.read_text();patches=[]
def replace(before,after):
    global code
    assert code.count(before)==1,before[:100]
    code=code.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "coarse_recovery.hpp"','#include "coarse_recovery.hpp"\n#include "streamed_observation.hpp"\n#include "../contact_general_window_offline/general_opportunity_input.hpp"')
replace('  auto metrics=fresh(','''  streamed_observation::Stream observation_stream(source,scene);
  auto stream_timing=fresh("scene_"+std::to_string(scene)+"_stream_timing.csv");
  stream_timing << "tick,now,estimator_s,packet_s,decision_s,through_events_and_plant_s,advanced\\n";
  auto opportunities=fresh("scene_"+std::to_string(scene)+"_opportunities.jsonl");
  auto metrics=fresh(''')
replace('const auto & frame=frames.at(tick);','const auto frame=observation_stream.next(frames.at(tick));')
replace('    bool newly_adopted=false, may_advance=false; std::string kind;', '''    bool newly_adopted=false, may_advance=false; std::string kind;
    const auto window_input=observed_common::forecast(frame,source,x,cache,parameters,1);
    const auto generated=generate_contact_opportunities(window_input,now,ContactPredictionPurpose::kOfflineSimulationJoint,source.proof_sha());
    opportunities << "{\\"tick\\":" << tick << ",\\"now\\":" << now << ",\\"status\\":" << int(generated.status)
      << ",\\"reason\\":" << std::quoted(generated.reason) << ",\\"all_source\\":";
    emit(opportunities,window_input.terminal_times_s);opportunities << ",\\"eligible\\":";emit(opportunities,generated.times_s);
    opportunities << ",\\"radii\\":[";
    for (int j=0;j<20;++j) {if(j){opportunities << ',';}opportunities << frame.endpoints[j].position_radius;}
    opportunities << "],\\"necessary_gap_widths\\":[";
    for (int j=0;j<20;++j) {if(j){opportunities << ',';}opportunities << .010-2.*frame.endpoints[j].position_radius;}
    opportunities << "],\\"actual_x\\":";emit(opportunities,TerminalNominalModel::pack_state(x));
    opportunities << ",\\"actual_previous\\":";emit(opportunities,TerminalNominalModel::pack_control(cache));opportunities << "}\\n";''')
replace('auto forecast=observed_common::forecast(frame,source,x,cache,parameters,1).forecast;', 'auto forecast=window_input.forecast;')
replace('    if (!may_advance) {break;}', '''    const auto finish_period=[&]() {
      const double whole=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      stream_timing << tick << ',' << now << ',' << observation_stream.estimator_seconds() << ','
        << observation_stream.packet_seconds() << ',' << elapsed << ',' << whole << ',' << may_advance << '\\n';
      require(whole<=.05,"stream period wall deadline including events and independent plant");
    };
    if (!may_advance) {finish_period();break;}''')
replace('      x=next;time=b;++samples;\n    }\n  }', '      x=next;time=b;++samples;\n    }\n    finish_period();\n  }')
(out/'streamed_recovery_test.cpp').write_text(code)
(out/'stream_harness_generation.json').write_text(json.dumps(dict(original=str(original),original_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),generated_sha256=hashlib.sha256(code.encode()).hexdigest(),patches=patches,parent_source_unchanged=True),indent=2)+'\n')
