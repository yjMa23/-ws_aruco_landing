"""Make one isolated, hash-locked instrumentation copy; never edit frozen math."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[4]
HERE = Path(__file__).resolve().parent
FROZEN = ROOT/'build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test'
THEORY_SHA = 'fc0732c785054d18871cb0385ccc05bd90ea98f37636e0bad9349ad60838ee12'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Overlay:
    def __init__(self, files):
        self.files = dict(files)
        self.changes = []

    def replace(self, path, before, after, count=1):
        actual = self.files[path].count(before)
        if actual != count:
            raise ValueError(f'anchor count {path}: expected {count}, got {actual}: {before[:90]!r}')
        self.files[path] = self.files[path].replace(before, after)
        self.changes.append(dict(file=path, before=before, after=after, exact_count=count))

    def entry(self, path, signature, name):
        self.replace(path, signature+'\n{', signature+'\n{\n  COST_SCOPE("'+name+'");')


def instrument(files):
    o = Overlay(files)
    p = 'contact_persistent_forest_offline/export_stream.cpp'
    o.replace(p, '    while(std::getline(std::cin,line)) {', '    while(std::getline(std::cin,line)) {\n      if(frames>=251) {throw std::invalid_argument("more than fixed251 frames");}\n      contact_cost::Frame cost_frame(static_cast<int>(frames));')
    o.replace(p, 'const auto start=Clock::now();const auto frame=p::Json::parse(line);', 'const auto start=Clock::now();p::Json frame;double time;bool available,recapture;\n      {COST_SCOPE("driver.parse_validate_reset");frame=p::Json::parse(line);')
    o.replace(p, 'const double time=frame["time"];const bool available=frame["available"].get<int>()==1,recapture=frame["recapture"].get<int>()==1;', 'time=frame["time"];available=frame["available"].get<int>()==1;recapture=frame["recapture"].get<int>()==1;')
    o.replace(p, '++frames;const auto parsed=Clock::now();double initialize_s=0.;', '++frames;cost_frame.identify(id,episode,tick,time);}\n      const auto parsed=Clock::now();double initialize_s=0.;\n      {COST_SCOPE("driver.append");')
    o.replace(p, '      const auto appended=Clock::now();', '      }const auto appended=Clock::now();\n      {COST_SCOPE("driver.initialize");')
    o.replace(p, 'axes[j]=std::make_unique<p::Axis>(j,history[j],time,sink,true,products);', 'axes[j]=[&] {COST_SCOPE("axis.construct");return std::make_unique<p::Axis>(j,history[j],time,sink,true,products);}();')
    o.replace(p, '      const auto initialized=Clock::now();', '      }const auto initialized=Clock::now();')
    o.replace(p, 'p::Json predictions=p::Json::array();\n      if(tick>=100)', 'p::Json predictions=p::Json::array();\n      {COST_SCOPE("driver.predict");if(tick>=100)')
    o.replace(p, '      const auto predicted=Clock::now();', '      }const auto predicted=Clock::now();')
    o.replace(p, '      const auto completed=Clock::now();p::Json published=predictions;', '      const auto completed=Clock::now();p::Json published;\n      {COST_SCOPE("driver.frame_pack");published=predictions;')
    o.replace(p, '      journal.write(p::Json{{"record","frame"}', '      }{COST_SCOPE("driver.frame_publish");journal.write(p::Json{{"record","frame"}')
    o.replace(p, '      const double through_flush=elapsed(start);journal.write(', '      }const double through_flush=elapsed(start);{COST_SCOPE("driver.timing_publish");journal.write(')
    o.replace(p, '{"ready",ready},{"H_s",0}},true);\n    }', '{"ready",ready},{"H_s",0}},true);}\n      cost_frame.finish(ready,initialize_s>0.);\n    }')
    o.replace(p, 'if(episode!=4 || tick!=600 || frames!=3005)', 'if(episode!=0 || tick!=250 || frames!=251)')
    o.replace(p, '"incomplete original five task stream"', '"incomplete fixed251 task stream"')
    o.replace(p, '  }catch(const std::exception & e)', '    contact_cost::ledger().summary={{"frames",frames},{"ready_frames",valid},{"axis_bootstraps",bootstraps},{"yaw_recaptures",recaptures}};\n    contact_cost::save(true);\n  }catch(const std::exception & e)')
    o.replace(p, 'return 1;}\n}', 'try {contact_cost::save(false);}catch(const std::exception & profile_error) {std::cerr<<p::Json{{"record","cost_exception"},{"message",profile_error.what()}}.dump()<<\'\\n\';}return 1;}\n}')

    p = 'contact_persistent_forest_offline/persistent_axis.cpp'
    o.replace(p, 'const auto summary=nf::solve_axis(axis,h,origin,[&](const Json & node) {', 'COST_SCOPE("axis.bootstrap");\n  const auto summary=nf::solve_axis(axis,h,origin,[&](const Json & node) {\n    COST_SCOPE("axis.bootstrap_callback");')
    o.replace(p, 'const f::FixedLeaf initial(l.spec,h,l.extra);l.support=std::make_unique<query_slot_offline::Support>(initial.problem());', 'const f::FixedLeaf initial=[&] {COST_SCOPE("axis.fixed_leaf_construct");return f::FixedLeaf(l.spec,h,l.extra);}();\n    l.support=[&] {COST_SCOPE("axis.queryslot_construct");return std::make_unique<query_slot_offline::Support>(initial.problem());}();')
    o.replace(p, 'if(!l.support->prime(slot,rows)) {', 'contact_cost::count("prime_attempts");if(![&] {COST_SCOPE("axis.prime");return l.support->prime(slot,rows);}()) {\n        contact_cost::count("prime_failures");')
    o.entry(p, 'void Axis::append(const f::Measurement & x)', 'axis.append')
    o.replace(p, 'const auto d=f::basis_direction(l.spec,I(x.time)-I(l.spec.reference),0);', 'contact_cost::count("append_leaf_batches");const auto d=f::basis_direction(l.spec,I(x.time)-I(l.spec.reference),0);')
    o.replace(p, '{++counters_[0];counters_[1]+=r.cached;counters_[2]+=r.fallback.backend_attempted;}', '{contact_cost::count("axis_calls");contact_cost::count("axis_cached",r.cached);contact_cost::count("axis_backend_calls",r.fallback.backend_attempted);++counters_[0];counters_[1]+=r.cached;counters_[2]+=r.fallback.backend_attempted;}')
    o.entry(p, 'Json Axis::certificate_record(Leaf & l,const std::vector<Json> & results)', 'axis.proof_record')
    o.entry(p, 'void Axis::tighten_observations(Leaf & l,const std::array<double,2> & products)', 'axis.rhs_build_apply')
    o.replace(p, 'l.support->tighten_bounds(rows,bounds);', 'contact_cost::count("rhs_batches");contact_cost::count("rhs_changed_rows",rows.size());\n  l.support->tighten_bounds(rows,bounds);')
    o.entry(p, 'bool Axis::exclude_if_empty(Leaf & l)', 'axis.phase')
    o.entry(p, 'bool Axis::contract(Leaf & l)', 'axis.contract')
    o.replace(p, 'if(!l.spec.harmonic || l.contracted_samples==history_.size()) {return true;}', 'contact_cost::count("contract_attempts");if(!l.spec.harmonic || l.contracted_samples==history_.size()) {contact_cost::count("contract_skipped");return true;}\n  contact_cost::count("contract_batches");')
    o.replace(p, 'auto r=l.support->support(18+2*j+k,q);', 'auto r=[&] {COST_SCOPE("axis.coefficient_support");return l.support->support(18+2*j+k,q);}();')
    o.entry(p, 'Json Axis::predict(double origin,bool proof,bool current_state)', 'axis.predict')
    o.replace(p, 'auto direction=f::basis_direction(l.spec,time-I(l.spec.reference),d);', 'auto direction=[&] {COST_SCOPE("axis.current_direction");return f::basis_direction(l.spec,time-I(l.spec.reference),d);}();')
    o.replace(p, 'auto r=l.support->support(2*(3*d+k)+(sign==1),q);', 'auto r=[&] {COST_SCOPE("axis.current_support");return l.support->support(2*(3*d+k)+(sign==1),q);}();')
    o.replace(p, 'if(current_state) {\n      native_continuous_offline::CurrentStateTaylor::Bounds bounds;', 'if(current_state) {\n      COST_SCOPE("axis.current_reference");native_continuous_offline::CurrentStateTaylor::Bounds bounds;')

    p = 'contact_native_forest_offline/forest.cpp'
    o.entry(p, 'Json phase(const n::Problem & p,Pool & pool)', 'forest.phase')
    o.entry(p, 'Json support(f::FixedLeaf & leaf,const std::vector<double> & q,Pool & pool)', 'forest.support')
    o.entry(p, 'Json nominal(const f::Specification & original,const History & h,double origin,double target)', 'forest.nominal')
    o.entry(p, 'Json solve_axis(int axis,const History & h,double origin,const std::function<void(const Json &)> & emit)', 'forest.solve_axis')
    o.replace(p, 'const auto task=todo.back();', 'COST_SCOPE("forest.node");contact_cost::count("forest_nodes");const auto task=todo.back();')
    o.replace(p, 'f::FixedLeaf leaf(s,h,inherited);', 'f::FixedLeaf leaf=[&] {COST_SCOPE("forest.base_construct");return f::FixedLeaf(s,h,inherited);}();')
    o.replace(p, 'f::FixedLeaf refined(s,h,extra);', 'f::FixedLeaf refined=[&] {COST_SCOPE("forest.refined_construct");return f::FixedLeaf(s,h,extra);}();')

    p = 'contact_incremental_halfspace_offline/fixed_leaf.cpp'
    o.replace(p, '  mode();\n  const int n=spec.scale.size();', '  COST_SCOPE("fixed_leaf.batch");mode();\n  const int n=spec.scale.size();')

    p = 'contact_query_slot_offline/query_slot.cpp'
    for signature, name in (
        ('void Support::append(const native_support_offline::Problem & p)', 'queryslot.append'),
        ('void Support::tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper)', 'queryslot.rhs'),
        ('bool Support::prepare(Basis & b,const std::vector<int> & rows)', 'queryslot.prepare'),
        ('bool Support::prime(std::size_t slot,const std::vector<int> & rows)', 'queryslot.prime'),
        ('Result Support::support(std::size_t slot,const std::vector<double> & q)', 'queryslot.support')):
        o.entry(p, signature, name)
    o.replace(p, '  const auto begin=Clock::now();Result out;', '  contact_cost::count("slot_calls");const auto begin=Clock::now();Result out;')
    o.replace(p, '  if(b.valid) {\n    bool feasible=true;', '  if(b.valid) {\n    COST_SCOPE("queryslot.check");bool feasible=true;')
    o.replace(p, 'const auto start=Clock::now();cached_basis_offline::Bound candidate;', 'COST_SCOPE("queryslot.cached_certificate");contact_cost::count("slot_cached");const auto start=Clock::now();cached_basis_offline::Bound candidate;')
    o.replace(p, '  const auto start=Clock::now();out.used_fallback=true;', '  COST_SCOPE("queryslot.fallback_and_prepare");contact_cost::count("slot_fallback");const auto start=Clock::now();out.used_fallback=true;')
    o.replace(p, 'cached_basis_offline::Cache candidate(solver_.problem(),{out.fallback.backend.dual});', 'COST_SCOPE("queryslot.backend_basis");cached_basis_offline::Cache candidate(solver_.problem(),{out.fallback.backend.dual});')
    o.replace(p, '  out.retighten_s=seconds(start);out.total_s=seconds(begin);return out;', '  out.retighten_s=seconds(start);out.total_s=seconds(begin);contact_cost::count("slot_backend_calls",out.fallback.backend_attempted);return out;')

    p = 'contact_reoptimized_support_offline/reoptimized_support.cpp'
    o.entry(p, 'void Session::append(const native_support_offline::Problem & p)', 'session.append')
    o.entry(p, 'void Session::tighten_bounds(const std::vector<int> & rows,const std::vector<double> & upper)', 'session.rhs')
    o.replace(p, '  using Matrix=Eigen::Matrix<Numeric,Eigen::Dynamic,Eigen::Dynamic>;', '  COST_SCOPE("session.support_impl");contact_cost::count("session_calls");\n  using Matrix=Eigen::Matrix<Numeric,Eigen::Dynamic,Eigen::Dynamic>;')
    o.replace(p, 'out.certificate=cache_.support(q);', 'out.certificate=[&] {COST_SCOPE("session.cache");return cache_.support(q);}();')
    o.replace(p, 'const auto start=Clock::now();bool valid=false;', 'COST_SCOPE("session.factor");contact_cost::count("factor_attempts");const auto start=Clock::now();bool valid=false;')
    o.replace(p, '    const auto certify=Clock::now();', '    {COST_SCOPE("session.certify");const auto certify=Clock::now();')
    o.replace(p, '    out.certify_s+=seconds(certify);', '    out.certify_s+=seconds(certify);}')
    o.replace(p, '    const auto scan=Clock::now();', '    COST_SCOPE("session.iteration");contact_cost::count("scan_passes");const auto scan=Clock::now();')
    o.replace(p, 'const auto pivot=Clock::now();', 'COST_SCOPE("session.pivot");const auto pivot=Clock::now();', 2)
    o.replace(p, '    out.backend=native_support_offline::solve(original_,q,false);', '    COST_SCOPE("session.backend");out.backend=native_support_offline::solve(original_,q,false);')
    o.replace(p, '  out.total_s=seconds(begin);return out;\n}\n}', '  out.total_s=seconds(begin);contact_cost::count("session_pivots",out.pivots);\n  contact_cost::metric("session.cache_s",out.cache_s);contact_cost::metric("session.basis_s",out.basis_s);contact_cost::metric("session.scan_s",out.scan_s);contact_cost::metric("session.pivot_s",out.pivot_s);contact_cost::metric("session.certify_s",out.certify_s);contact_cost::metric("session.backend_whole_s",out.backend_whole_s);return out;\n}\n}')

    p = 'contact_native_support_offline/native_support.cpp'
    o.replace(p, '  validate(p,q,phase);\n  if(raw.size()', '  COST_SCOPE("native.certify");contact_cost::count("native_certificates");validate(p,q,phase);\n  if(raw.size()')
    o.entry(p, 'Result solve(const Problem & p,const std::vector<double> & q,bool phase)', 'native.solve')
    o.replace(p, '  const auto begin=Clock::now();validate(p,q,phase);', '  contact_cost::count("native_calls");contact_cost::count("native_phase_calls",phase);const auto begin=Clock::now();validate(p,q,phase);')
    o.replace(p, 'const auto prepared=Clock::now();d_dense_qp_ipm_solve(&qp,&sol,&arg,&workspace);const auto solved=Clock::now();', 'const auto prepared=Clock::now();{COST_SCOPE("native.solve_kernel");d_dense_qp_ipm_solve(&qp,&sol,&arg,&workspace);}const auto solved=Clock::now();')
    o.replace(p, 'out.total_s=seconds(begin,certified);return out;', 'out.total_s=seconds(begin,certified);contact_cost::count("native_iterations",out.iterations);contact_cost::count("native_invalid",!out.valid);\n  contact_cost::metric("native.prepare_s",out.prepare_s);contact_cost::metric("native.solve_s",out.solve_s);contact_cost::metric("native.certify_s",out.certify_s);return out;')

    p = 'contact_persistent_forest_offline/continuous_snapshot.cpp'
    o.entry(p, 'Json continuous_snapshot(const Json & axes,double origin,\n  const native_continuous_offline::Envelope & envelope,bool proof)', 'continuous.total')
    o.replace(p, 'if(current) {for(int k=0;k<200;++k) {', 'if(current) {COST_SCOPE("continuous.taylor_cells");for(int k=0;k<200;++k) {')
    o.replace(p, '  for(const auto & cell:cells) {', '  {COST_SCOPE("continuous.geometry_pack");for(const auto & cell:cells) {')
    o.replace(p, '  Json out={{"rate",', '  }Json out={{"rate",')

    p = 'contact_prediction_journal_offline/journal.cpp'
    o.entry(p, 'void Writer::write(Json record,bool flush)', 'journal.total')
    o.replace(p, '  const bool text=trajectory(record);', '  const bool text=trajectory(record);contact_cost::count("journal_packets");contact_cost::count("journal_trajectory_packets",text);contact_cost::count("journal_proof_packets",!text);')
    o.replace(p, 'if(!framed_) {output_<<record.dump()<<\'\\n\';}', 'if(!framed_) {std::string encoded;{COST_SCOPE("journal.encode");encoded=record.dump();}contact_cost::count("journal_payload_bytes",encoded.size());{COST_SCOPE("journal.write");output_<<encoded<<\'\\n\';}}')
    o.replace(p, '    canonicalize(record);', '    {COST_SCOPE("journal.canonicalize");canonicalize(record);}')
    o.replace(p, '    if(text) {json=record.dump();}else {cbor=Json::to_cbor(record);}', '    {COST_SCOPE("journal.encode");if(text) {json=record.dump();}else {cbor=Json::to_cbor(record);}}')
    o.replace(p, '    output_.write(header.data(),header.size());', '    contact_cost::count("journal_payload_bytes",size);contact_cost::count("journal_header_bytes",header.size());\n    COST_SCOPE("journal.write");output_.write(header.data(),header.size());')
    o.replace(p, '  if(flush) {output_.flush();}', '  if(flush) {COST_SCOPE("journal.flush");contact_cost::count("journal_flushes");output_.flush();}')

    p = 'contact_persistent_forest_offline/CMakeLists.txt'
    o.replace(p, 'project(contact_persistent_forest_offline LANGUAGES CXX)', 'project(contact_persistent_forest_offline LANGUAGES CXX)\nif(NOT DEFINED COST_ENABLED)\n  set(COST_ENABLED 0)\nendif()\nif(NOT COST_ENABLED MATCHES "^[01]$")\n  message(FATAL_ERROR "COST_ENABLED must be0 or1")\nendif()\nadd_compile_definitions(COST_ENABLED=${COST_ENABLED})')
    for path in list(o.files):
        if path.endswith('.cpp'):
            o.files[path] = '#include "../contact_source_cost_breakdown_offline/profile.hpp"\n'+o.files[path]
            o.changes.append(dict(file=path, before='', after='profile include', exact_count=1))
    return o


def prepare(run, output):
    receipt_path = run/'theory_before_implementation.json'
    if sha(receipt_path) != THEORY_SHA:
        raise ValueError('implementation-before-theory receipt SHA mismatch')
    receipt = json.loads(receipt_path.read_text())
    erratum_path = run/'erratum_before_execution.json'
    erratum = json.loads(erratum_path.read_text())
    if (erratum['previous_receipt'] != THEORY_SHA or erratum['new_theory_sha256'] !=
            'e11c6eb2a528396eb7d00e5dca4f40e0649e093a81b6ef645edcedd8d71753be'):
        raise ValueError('unexpected theory count erratum')
    for section in ('theory_and_build', 'frozen_source_files'):
        for name, digest in receipt[section].items():
            if name == 'docs/theory/CONTACT_SOURCE_COST_BREAKDOWN.md':
                digest = erratum['new_theory_sha256']
            if sha(ROOT/name) != digest:
                raise ValueError('frozen source/contract SHA differs: '+name)
    paths = [
        'contact_persistent_forest_offline/export_stream.cpp', 'contact_persistent_forest_offline/persistent_axis.cpp',
        'contact_persistent_forest_offline/continuous_snapshot.cpp', 'contact_persistent_forest_offline/CMakeLists.txt',
        'contact_native_forest_offline/forest.cpp', 'contact_incremental_halfspace_offline/fixed_leaf.cpp',
        'contact_query_slot_offline/query_slot.cpp', 'contact_reoptimized_support_offline/reoptimized_support.cpp',
        'contact_native_support_offline/native_support.cpp', 'contact_prediction_journal_offline/journal.cpp']
    original = {name: (FROZEN/name).read_text() for name in paths}
    overlay = instrument(original)
    if output.exists():
        raise FileExistsError(output)
    shutil.copytree(FROZEN, output)
    header = output/'contact_source_cost_breakdown_offline/profile.hpp'
    header.parent.mkdir()
    shutil.copyfile(HERE/'profile.hpp', header)
    for name, data in overlay.files.items():
        (output/name).write_text(data)
    labels = '\n'.join(overlay.files.values())
    manifest = dict(theory_receipt_sha256=sha(receipt_path), generator_sha256=sha(Path(__file__)),
        erratum_sha256=sha(erratum_path),
        profile_header_sha256=sha(header), source=str(FROZEN), output=str(output), changes=overlay.changes,
        files={name: dict(original_sha256=sha(FROZEN/name), generated_sha256=sha(output/name)) for name in paths},
        scope_catalog=sorted(set(re.findall(r'COST_SCOPE\("([^"]+)"\)', labels))),
        counter_catalog=sorted(set(re.findall(r'contact_cost::count\("([^"]+)"', labels))),
        legacy_catalog=sorted(set(re.findall(r'contact_cost::metric\("([^"]+)"', labels))),
        no_original_files_modified=True, no_source_or_solver_executed=True)
    with (run/'generation_manifest.json').open('x') as target:
        json.dump(manifest, target, indent=2)
        target.write('\n')
    print(json.dumps(dict(output=str(output), changed_files=len(paths), anchors=len(overlay.changes))), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    prepare(args.run.resolve(), args.output.resolve())
