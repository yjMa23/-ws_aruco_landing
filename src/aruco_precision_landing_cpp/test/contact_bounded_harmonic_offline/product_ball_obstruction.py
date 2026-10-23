"""Exact necessary exclusion of an exported position/SO3-ball Cartesian product."""
import argparse,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path


def certificate(position,rotation):
    if not math.isfinite(position)or not math.isfinite(rotation)or min(position,rotation)<0:
        raise ValueError('finite nonnegative ball radii required')
    diagonal_square=F(.25)**2+F(.264)**2;diagonal=math.sqrt(float(diagonal_square))
    while F(diagonal)**2>diagonal_square:diagonal=math.nextafter(diagonal,-math.inf)
    t=min(F(rotation),F(1));sine=t-t**3/6+t**5/120-t**7/5040
    lower=2*F(position)+F(diagonal)*sine;limit=F(.01)
    return dict(position_radius_m=position,rotation_radius_rad=rotation,diagonal_lower_m=diagonal,
                sine_rational_lower=str(sine),exact_rational_width_lower=str(lower),capture_width_m=.01,
                exact_excess_lower=str(lower-limit),status='CERTIFIED_PRODUCT_SET_EMPTY'if lower>limit else'UNRESOLVED')


def verify(record):
    p=F(record['position_radius_m']);r=F(record['rotation_radius_rad']);d=F(record['diagonal_lower_m'])
    assert p>=0 and r>=0 and 0<d and d*d<=F(.25)**2+F(.264)**2
    t=min(r,F(1));sine=t-t**3/6+t**5/120-t**7/5040
    assert F(record['sine_rational_lower'])==sine and sine>=0
    lower=2*p+d*sine;assert F(record['exact_rational_width_lower'])==lower
    assert record['capture_width_m']==.01 and F(record['exact_excess_lower'])==lower-F(.01)
    assert record['status']==('CERTIFIED_PRODUCT_SET_EMPTY'if lower>F(.01)else'UNRESOLVED')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    load=lambda p:json.loads(p.read_text());sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    protocol=load(run/'protocol_before_implementation.json');parent=Path(protocol['parent_run'])
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for name,expected in load(parent/'prediction_freeze.json')['sha256'].items():assert sha(parent/name)==expected
    for name,expected in protocol['docs_sha256'].items():assert sha(root/name)==expected
    assert sha(root/'src/aruco_precision_landing_cpp/src/deck_plane_geometry.cpp')==protocol['geometry_source_sha256']
    assert sha(root/'src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp')==protocol['constraint_source_sha256']
    index=load(parent/'development/index.json');assert len(index['cases'])==20;records=[]
    for entry in index['cases']:
        path=parent/'development'/entry['case']/'result.json';assert sha(path)==entry['result_sha256'];result=load(path);assert result['complete']
        for point in result['forecast']:
            value=certificate(point['bounds'][0],point['bounds'][2]);verify(value)
            records.append(dict(case=entry['case'],tau=point['tau'],source_result_sha256=sha(path),**value))
    report=dict(pass_=True,records=records,certified_empty=sum(row['status']=='CERTIFIED_PRODUCT_SET_EMPTY'for row in records),
                unresolved=sum(row['status']=='UNRESOLVED'for row in records),GT_read=False,observation_impossibility_proven=False,H_s=0)
    with(run/'report.json').open('x')as stream:json.dump(report,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps({k:v for k,v in report.items()if k!='records'}),flush=True)


if __name__=='__main__':main()
