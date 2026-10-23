"""Materialize exact successful cold raw files from persistent base+timing overlays."""
import argparse,json
from pathlib import Path
from timing_overlay import restore,sha

def main():
    p=argparse.ArgumentParser();p.add_argument('--delivery',required=True,type=Path);p.add_argument('--output-dir',required=True,type=Path);a=p.parse_args();r=a.delivery.resolve();bundle=r/'bundle';out=a.output_dir.resolve();out.mkdir(parents=True,exist_ok=True);manifest=json.loads((r/'cold_timing_overlay_manifest.json').read_text());assert manifest['pass_']
    for x in manifest['members']:
        base=bundle/x['base_path'];overlay=bundle/'repo/build/contact_native_forest_delivery_20261019'/x['overlay_path'];assert base.is_relative_to(bundle)and overlay.is_relative_to(bundle);assert sha(base)==x['base_sha256']and sha(overlay)==x['overlay_sha256'];target=out/Path(x['cold_original_path']).name
        if target.exists():assert sha(target)==x['cold_sha256'];continue
        restore(base,overlay,target,x['cold_sha256']);print('EXACT_COLD_LITERAL_RESTORED',target.name,flush=True)
if __name__=='__main__':main()
