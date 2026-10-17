"""Independent MT/libstdc++11 normal stream, sensor geometry and measurement-time audit."""
import argparse,csv,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np

def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path);value=importlib.util.module_from_spec(spec);spec.loader.exec_module(value);return value

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--gnss',type=Path,required=True);parser.add_argument('--source',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);a=parser.parse_args();assert not a.output.exists()
    test=Path(__file__).resolve().parents[1];mt=load('gnss_mt_reference',test/'synthetic_prediction_offline/test_controller_development_source.py').MT19937
    sensor=load('gnss_profile_reference',test/'synthetic_prediction_offline/test_synthetic_prediction_reference.py');rows=list(csv.DictReader(a.gnss.open()));profiles=list(csv.DictReader((a.source/'episodes.csv').open()));assert len(rows)==750 and len(profiles)==5
    def ecef(latitude,longitude,height):
        lat,lon=np.deg2rad([latitude,longitude]);f=1/298.257223563;e2=f*(2-f);n=6378137/math.sqrt(1-e2*math.sin(lat)**2)
        return np.array([(n+height)*math.cos(lat)*math.cos(lon),(n+height)*math.cos(lat)*math.sin(lon),(n*(1-e2)+height)*math.sin(lat)])
    lat0,lon0=47.397971057728974,8.546163739800146;lat,lon=np.deg2rad([lat0,lon0]);origin=ecef(lat0,lon0,0.)
    rot=np.array([[-math.sin(lon),math.cos(lon),0.],[-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)],[math.cos(lat)*math.cos(lon),math.cos(lat)*math.sin(lon),math.sin(lat)]])
    maximum_p=maximum_v=0.;draws=[]
    for scene,p in enumerate(profiles):
        random=mt(1);saved=None;count=0
        def uniform():
            nonlocal count
            low=random.raw();high=random.raw();count+=2;return (low+high*4294967296.)/18446744073709551616.
        def normal():
            nonlocal saved
            if saved is not None:value=saved;saved=None;return value
            while True:
                x=2*uniform()-1;y=2*uniform()-1;r2=x*x+y*y
                if 0<r2<=1:break
            mult=math.sqrt(-2*math.log(r2)/r2);saved=x*mult;return y*mult
        selected=[r for r in rows if int(r['scene'])==scene];assert len(selected)==150
        for j,r in enumerate(selected):
            now=1000.+j*.2;assert abs(float(r['sample_s'])-now)<1e-12 and abs(float(r['release_s'])-now-.1)<1e-12
            position,velocity,*_=sensor.truth(p,j*.2)
            # Recorded GCC11 evaluates the three position constructor arguments right-to-left.
            nz,nn,ne=normal(),normal(),normal();noise_p=np.array([.8*ne,.8*nn,1.5*nz]);noise_v=.1*np.array([normal(),normal(),normal()])
            measured=rot@(ecef(*[float(r[k])for k in ['latitude_deg','longitude_deg','altitude_m']])-origin)
            expected=position[[1,0,2]]*[1,1,-1]+noise_p;errp=float(np.max(np.abs(measured-expected)));maximum_p=max(maximum_p,errp);assert errp<=1e-7,(scene,j,errp)
            measured_v=np.array([float(r[k])for k in ['ve','vn','vu']]);expected_v=velocity[[1,0,2]]*[1,1,-1]+noise_v;errv=float(np.max(np.abs(measured_v-expected_v)));maximum_v=max(maximum_v,errv);assert errv<=1e-12,(scene,j,errv)
        draws.append(count)
    result=dict(pass_=True,measurements=750,episodes=5,source_role='development',gaussian_std_position_enu_m=[.8,.8,1.5],gaussian_std_velocity_mps=.1,release_delay_s=.1,independent_MT_uint32_draws_by_episode=draws,maximum_sensor_position_difference_m=maximum_p,maximum_sensor_velocity_difference_mps=maximum_v,gnss_sha256=hashlib.sha256(a.gnss.read_bytes()).hexdigest(),controller_truth_input=False,real_safety_probability=False,compiler_normal_stream_scope='recorded GCC11/libstdc++11 only; no cross-library bit portability claim')
    with a.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps(result))
if __name__=='__main__':main()
