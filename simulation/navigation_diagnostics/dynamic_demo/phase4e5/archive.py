"""Compress this phase's high-volume physics evidence after analysis."""
import gzip
import hashlib
from pathlib import Path
import shutil
import sys


def digest(stream):
    with stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def archive(folder):
    paths=[folder/'poses.csv',folder/'contacts.csv',
           *sorted(folder.glob('tracking-*.csv')),*sorted(folder.glob('bounds-*.csv'))]
    entries=[]
    for src in paths:
        expected=digest(src.open('rb'))
        destination=src.with_suffix('.csv.gz')
        assert not destination.exists(),destination
        with src.open('rb') as original,gzip.open(destination,'wb',compresslevel=1) as compressed:
            shutil.copyfileobj(original,compressed)
        if digest(gzip.open(destination,'rb'))!=expected:
            raise RuntimeError(f'Decompression failed verification for {src}')
        entries.append(f'{expected}  {src.name}')
    (folder/'decompressed-physics.sha256').write_text('\n'.join(entries)+'\n')
    for src in paths:
        src.unlink()


if __name__=='__main__':
    archive(Path(sys.argv[1]))
