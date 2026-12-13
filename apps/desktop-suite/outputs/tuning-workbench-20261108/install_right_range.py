"""Install the extended right endpoint on the matching, idle competition release."""
from pathlib import Path
import fcntl
import os
import subprocess
import tempfile

def install_right_range(active):
    active = Path(active)
    schema = active / 'tuning_schema.py'
    config = active / 'config.py'
    cfg = config.read_text(encoding='utf8')
    src = schema.read_text(encoding='utf8')
    row, = [line for line in src.splitlines() if "key='steering_right_pwm'" in line]
    if 'min=500,' in row and 'RIGHT_SERVO_PWM_FLOOR = 500\n' in cfg:
        return
    if active.name != 'rpp-gyro-predict-20261118-225934':
        raise ValueError('请先核对该控制版本的右舵端点')
    with open('/tmp/duoia-mission.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        if subprocess.run(['fuser','/dev/car'],capture_output=True).returncode != 1:
            raise ValueError('请在本轮结束、车辆空闲后启用新端点')
        driver = (active/'brake_driver.py').read_text()
        if 'str(RIGHT_SERVO_PWM_FLOOR)' not in driver or not any(x in row for x in ('min=1000,','min=950,','min=500,')) or not any('RIGHT_SERVO_PWM_FLOOR = '+x+'\n' in cfg for x in ('500','950','1000')):
            raise ValueError('右舵配置与已验证版本不符')
        for path, original, updated in [
            (config,cfg,cfg.replace('RIGHT_SERVO_PWM_FLOOR = 1000\n','RIGHT_SERVO_PWM_FLOOR = 500\n').replace('RIGHT_SERVO_PWM_FLOOR = 950\n','RIGHT_SERVO_PWM_FLOOR = 500\n').replace('[1000,1499]','[500,1499]').replace('[950,1499]','[500,1499]')),
            (schema,src,src.replace(row,row.replace('min=1000,','min=500,').replace('min=950,','min=500,')))]:
            if original == updated:
                continue
            if path.read_text(encoding='utf8') != original:
                raise ValueError('配置已并发更新，请重试')
            compile(updated,str(path),'exec')
            backup = path.with_suffix('.py.before-right500')
            if not backup.exists():
                backup.write_bytes(path.read_bytes())
            with tempfile.NamedTemporaryFile(dir=active,delete=False) as f:
                f.write(updated.encode('utf8'))
            os.chmod(f.name,path.stat().st_mode)
            os.replace(f.name,path)
