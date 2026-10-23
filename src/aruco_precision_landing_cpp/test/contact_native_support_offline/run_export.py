"""Feed the exact frozen compressed stdin stream; stdout is the native raw journal."""
import argparse,hashlib,json,lzma,subprocess
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--binary',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
for name,digest in json.loads((r/'benchmark_protocol_before_execution.json').read_text())['sha256'].items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest,name
data=lzma.decompress((r/'fixtures.txt.xz').read_bytes());result=subprocess.run([str(args.binary.resolve())],input=data,check=False);raise SystemExit(result.returncode)
