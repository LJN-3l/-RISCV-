from pathlib import Path
import ast,hashlib,json,sys
root=Path(__file__).resolve().parent
import numpy,scipy,PIL
from config import CFG
from mapped_cones import scan
from mapped_s_planner import plan
from route_package import load
from duoia_vehicle_ssh import run
for folder in ['planner','transport','remote']:
 for p in (root/folder).glob('*.py'):ast.parse(p.read_text(encoding='utf-8-sig'),filename=str(p))
assert (root/'tools/plink.exe').is_file()
manifest=root/'SHA256.json'
if manifest.exists():
 errors=[name for name,h in json.loads(manifest.read_text(encoding='utf-8')).items() if not (root/name).is_file() or hashlib.sha256((root/name).read_bytes()).hexdigest()!=h]
 if errors:raise SystemExit('Package files changed or missing: '+str(errors))
print('PASS: bundled Python, NumPy, SciPy, Pillow, planner imports, source syntax and files.')
print('Versions:',sys.version.split()[0],numpy.__version__,scipy.__version__,PIL.__version__)
print('Parameters:',json.dumps(CFG.to_dict()))
print('Offline check only. No vehicle connection and no motor operation.')
