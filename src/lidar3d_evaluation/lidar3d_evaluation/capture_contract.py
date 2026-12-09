"""Truth-independent frame selection and immutable output boundary."""
from pathlib import Path

def first_triplet(stamp_sequences,barrier_ns):
    values=sorted((int(t),int(s)) for t,s in stamp_sequences if t>=barrier_ns)
    for i in range(len(values)-2):
        v=values[i:i+3]
        if all(v[j+1][1]==v[j][1]+1 and 0<v[j+1][0]-v[j][0]<=150000000 for j in range(2)) and v[-1][0]-v[0][0]<=300000000:return [t for t,s in v]
    return None

def new_run_directory(parent,ident):
    if not ident or Path(ident).name!=ident or ident in ['.','..']:raise ValueError('one safe run directory component required')
    path=Path(parent)/ident;path.mkdir(parents=True,exist_ok=False);return path
