# Restore ordinary Python script-directory imports for this portable bundle.
import os,sys
from pathlib import Path
root=Path(__file__).resolve().parent.parent
for directory in [root/'planner',root/'transport',root/'remote']:
 sys.path.insert(0,str(directory))
os.environ.setdefault('PYTHONUTF8','1')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
os.environ.setdefault('OMP_NUM_THREADS','1')

sys.dont_write_bytecode=True
