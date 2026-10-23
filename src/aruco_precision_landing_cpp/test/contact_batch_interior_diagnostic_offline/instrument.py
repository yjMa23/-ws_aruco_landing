"""Generate a failure-only diagnostic copy; exact inverse guards arithmetic text."""
import argparse
import hashlib
from pathlib import Path

EXPECTED_SHA='a2ddafe6becd1ba91d77730357c0dafa672856d715b0d55a55ea0cc9d9fe6e61'
ANCHOR='      Eigen::LLT<M> factor(h);need(factor.info()==Eigen::Success,"LLT_FAILURE");'
HEAD='#include <stdexcept>'
ALIASES='using I=Interval;'
INCLUDES='\n#include <nlohmann/json.hpp>\n#include <iostream>\n#include <xmmintrin.h>'
HELPER=r'''
// 仅失败后读取既有状态；不计算新Newton步或修改任何数值候选。
nlohmann::json diagnostic_matrix(const M & matrix)
{
  using J=nlohmann::json;J values=J::array();
  for(int r=0;r<matrix.rows();++r) {for(int c=0;c<matrix.cols();++c) {
    const double x=matrix(r,c);values.push_back(std::isfinite(x)?J(x):J(std::isnan(x)?"NaN":x>0?"+Infinity":"-Infinity"));
  }}return {{"rows",matrix.rows()},{"columns",matrix.cols()},{"values",values}};
}
'''
HOOK=r'''      Eigen::LLT<M> factor(h);
      if(factor.info()!=Eigen::Success) {
        using J=nlohmann::json;
        J available=J::array();
        for(std::size_t j=0;j<out.size();++j) {
          if(out[j].valid && !out[j].point.empty()) {available.push_back({{"query_id",j},{"iterations",out[j].iterations},{"done",lanes[j].done},{"point",out[j].point}});}
        }
        const J trace={{"record","case0_llt_failure"},{"lane",k},{"iteration",iteration},{"q",queries[k]},
          {"factor_info",static_cast<int>(factor.info())},{"nearest",std::fegetround()==FE_TONEAREST},{"mxcsr",_mm_getcsr()},
          {"G_original",diagnostic_matrix(p.original)},{"h_original",diagnostic_matrix(p.bounds)},
          {"G",diagnostic_matrix(p.g)},{"h",diagnostic_matrix(p.h)},{"rho",diagnostic_matrix(p.rho)},
          {"x",diagnostic_matrix(lane.x)},{"s",diagnostic_matrix(lane.s)},{"w",diagnostic_matrix(lane.w)},
          {"c",diagnostic_matrix(lane.c)},{"rp",diagnostic_matrix(rp)},{"rd",diagnostic_matrix(rd)},
          {"diagonal",diagnostic_matrix(diagonal)},{"H",diagnostic_matrix(h)},
          {"factor_raw",diagnostic_matrix(factor.matrixLLT())},{"available_points",available},{"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}};
        std::cerr<<trace.dump()<<'\n'<<std::flush;
      }
      need(factor.info()==Eigen::Success,"LLT_FAILURE");'''


def instrument(source,expected_sha):
    if hashlib.sha256(source.encode()).hexdigest()!=expected_sha:raise ValueError('SOURCE_SHA')
    if any(source.count(x)!=1 for x in(ANCHOR,HEAD,ALIASES)):raise ValueError('UNIQUE_ANCHORS')
    result=source.replace(HEAD,HEAD+INCLUDES).replace(ALIASES,ALIASES+HELPER).replace(ANCHOR,HOOK)
    recovered=result.replace(HOOK,ANCHOR).replace(ALIASES+HELPER,ALIASES).replace(HEAD+INCLUDES,HEAD)
    if recovered!=source:raise ValueError('INVERSE_NOT_IDENTICAL')
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    text=instrument(a.source.read_text(),EXPECTED_SHA)
    if a.output.exists():
        if a.output.read_text()!=text:raise ValueError('EXISTING_OUTPUT_CHANGED')
    else:
        with a.output.open('x')as out:out.write(text)


if __name__=='__main__':main()
