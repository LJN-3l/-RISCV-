"""Pinned SSH transport for a locally configured vehicle."""
import os
import shutil
import base64
from pathlib import Path
import subprocess
import sys
import tempfile
import ipaddress


def check_result(result):
    """Expose SSH stderr without passwords, command strings or temporary paths."""
    if not result.returncode:
        return result
    detail = result.stderr.decode('utf-8', errors='replace').strip()
    password = os.environ.get('DUOIA_SSH_PASSWORD')
    if password:
        detail = detail.replace(password, '[redacted]')
    if 'Vehicle serial mismatch' in detail:
        message = '车辆身份不匹配：当前 IP 不是此页面对应的小车。请切换主力车/备用车页面后重试。'
    elif any(s in detail.lower() for s in ('access denied', 'authentication failed', 'unable to authenticate')):
        message = 'SSH 认证失败：请检查配置的 SSH 用户名和密码。'
    elif 'Cannot answer interactive prompts' in detail:
        message = 'SSH 需要交互认证，但自动连接无法继续。请核对 SSH 密码及车端登录设置。'
    else:
        message = 'SSH 检查失败：' + (detail[-1800:] or '远端未返回错误详情，退出码 '+str(result.returncode))
    raise RuntimeError(message)


def run(source, timeout=45):
    raw_address = os.environ.get('DUOIA_HOST', '')
    if not raw_address:raise ValueError('请填写小车局域网地址')
    address = str(ipaddress.ip_address(raw_address))
    username = os.environ.get('DUOIA_SSH_USERNAME', '').strip()
    hostkey = os.environ.get('DUOIA_SSH_HOSTKEY', '').strip()
    password = os.environ.get('DUOIA_SSH_PASSWORD', '')
    if not username:raise ValueError('请先配置 SSH 用户名')
    if not hostkey.startswith('SHA256:'):raise ValueError('请先配置并核对 SSH 主机指纹')
    if not password:raise ValueError('请输入车辆 SSH 密码')
    serial = os.environ.get('DUOIA_EXPECTED_SERIAL', '').strip()
    if not serial:raise ValueError('请先配置本车板卡序列号')
    secret = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', delete=False, encoding='utf-8') as fh:
            secret = fh.name
            fh.write(password)
        if serial:
            source = "from pathlib import Path as _IdentityPath\nassert _IdentityPath('/proc/device-tree/serial-number').read_text().strip('\\0 \\n') == " + repr(serial) + ", 'Vehicle serial mismatch; command cancelled'\n" + source
        data = source.encode()
        command = "python3 -c 'import sys;exec(sys.stdin.buffer.read("+str(len(data))+").decode())'"
        return subprocess.run([os.environ.get('DUOIA_PLINK') or shutil.which('plink') or str(Path(__file__).resolve().parents[1]/'tools/plink.exe'), '-ssh', '-batch', '-no-antispoof',
            '-hostkey', hostkey,
            '-pwfile', secret, username + '@' + address, command],
            input=data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
    finally:
        if secret:
            Path(secret).unlink(missing_ok=True)


if __name__ == '__main__':
    result = run(Path(sys.argv[1]).read_text(encoding='utf-8'), timeout=55)
    sys.stdout.buffer.write(result.stdout)
    sys.stderr.buffer.write(result.stderr)
    sys.exit(result.returncode)
