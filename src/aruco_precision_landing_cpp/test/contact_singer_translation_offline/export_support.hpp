#pragma once
#include <fstream>
#include <iomanip>
namespace {
const observed_common::Source & source(){const auto * path=std::getenv("CONTACT_OBSERVED_EXPORT");const auto * proof=std::getenv("CONTACT_OBSERVED_PROOF");if(!path||!proof){throw std::runtime_error("authenticated source environment missing");}static const observed_common::Source value(path,proof);return value;}
std::ofstream fresh(const char * name){if(std::filesystem::exists(name)){throw std::runtime_error("refuse existing intercept evidence");}std::ofstream o(name);o.exceptions(std::ios::badbit|std::ios::failbit);o<<std::setprecision(17);return o;}
void output(std::ostream & o,const observed_common::Frame & f,const std::vector<observed_prediction_offline::Mean> & points,const char * scene){
 const auto prefix=[&](){o<<f.episode<<",development,"<<scene<<','<<f.seed<<','<<f.tick<<','<<f.origin_time;};
 if(!f.raw_prediction_valid){prefix();o<<",0,"<<f.update_status<<",-1,0,-1,0";for(int j=0;j<19;++j){o<<",0";}o<<'\n';return;}
 for(std::size_t i=0;i<points.size();++i){const auto & m=points[i];prefix();o<<",1,"<<f.update_status<<','<<f.raw_observation_age<<','<<f.legacy_horizon<<','<<m.tau<<','<<f.legacy_trusted[i];for(auto * v:{&m.p,&m.v,&m.a}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<','<<m.q.w()<<','<<m.q.x()<<','<<m.q.y()<<','<<m.q.z();for(auto * v:{&m.w,&m.alpha}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<'\n';}
}
}
