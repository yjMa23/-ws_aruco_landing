"""新证明的独占、fsync无损JSON保存；不解释或授予数学资格。"""
import gzip
import hashlib
import io
import json
import os
from pathlib import Path


def read_json(path, **kwargs):
    path = Path(path)
    opener = gzip.open if path.suffix == '.gz' else open
    try:
        with opener(path, 'rt', encoding='utf-8') as stream:
            return json.load(stream, **kwargs)
    except (EOFError, UnicodeError) as error:
        raise OSError('INCOMPLETE_OR_INVALID_PROOF_ENCODING: '+str(path)) from error


def write_json(path, value):
    path = Path(path)
    with path.open('xb') as raw:
        if path.suffix == '.gz':
            with gzip.GzipFile(filename='', mode='wb', fileobj=raw, compresslevel=6, mtime=0) as compressed:
                with io.TextIOWrapper(compressed, encoding='utf-8', newline='\n') as stream:
                    json.dump(value, stream, sort_keys=True, separators=(',', ':'), allow_nan=False)
                    stream.write('\n')
        else:
            for chunk in json.JSONEncoder(sort_keys=True, separators=(',', ':'), allow_nan=False).iterencode(value):
                raw.write(chunk.encode('utf-8'))
            raw.write(b'\n')
        raw.flush(); os.fsync(raw.fileno())
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''): digest.update(chunk)
    return dict(path=str(path.resolve()), bytes=path.stat().st_size, sha256=digest.hexdigest())
