"""Open the tuning console with both isolated vehicle slots available."""
from pathlib import Path
import runpy, sys
launcher=Path(__file__).resolve().parent.parent/'website-bridge-20261118/launcher.py'
sys.argv=[str(launcher),'--local','--tuning']
runpy.run_path(str(launcher),run_name='__main__')
