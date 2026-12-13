"""Fixed vehicle slots. Each slot runs in its own process and data directory."""
import json
import os
import ipaddress
import secrets
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Fill in values for your own vehicle. Passwords are entered in the local UI.
SSH_USERNAME = ''
SSH_HOSTKEY = ''  # Verified PuTTY SHA256 host key
PROFILES = {
    'main': dict(id='main', name='主力车', serial='',
                 mapping_port=8772, tuning_port=8770,
                 mapping_command='bash ~/duoia/manual_mapping/start_manual_mapping.sh --desktop',
                 summary='配置本车板卡序列号后，可使用遥控建图、路线规划和调参。'),
    'backup': dict(id='backup', name='备用车', serial='',
                   mapping_port=8782, tuning_port=8780,
                   mapping_command='bash ~/duoia/manual_mapping/start_manual_mapping.sh --desktop',
                   summary='独立的第二辆车配置；连接前填写序列号并核对 SSH 主机指纹。'),
}


def selected():
    key = os.environ.get('DUOIA_VEHICLE', 'main')
    if key not in PROFILES:
        raise ValueError('Unknown vehicle slot: ' + key)
    return dict(PROFILES[key])


PROFILE = selected()


def check_host(host):
    ip = ipaddress.ip_address(host)
    if ip.version != 4 or not ip.is_private or ip.is_loopback or ip.is_multicast or ip.is_unspecified or ip.is_reserved or int(ip) == 0xffffffff:
        raise ValueError('请填写小车局域网 IPv4 地址')
    return str(ip)


def require_connection_config():
    if not PROFILE['serial'].strip():
        raise ValueError('请先在 vehicle_profiles.py 中填写当前车辆的板卡序列号')
    if not SSH_USERNAME.strip():
        raise ValueError('请先在 vehicle_profiles.py 中填写 SSH 用户名')
    if not SSH_HOSTKEY.startswith('SHA256:'):
        raise ValueError('请先在 vehicle_profiles.py 中填写并核对 SSH 主机指纹')


def connection_path():
    return Path(os.environ.get('DUOIA_CONNECTION_DIR', str(HERE/'connections')))/(PROFILE['id']+'.json')


def saved_host():
    path = connection_path()
    return json.loads(path.read_text(encoding='utf-8')).get('host','') if path.exists() else ''


def save_host(host):
    host = check_host(host)
    path = connection_path(); path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name+'.tmp-'+secrets.token_hex(8))
    try:
        temp.write_text(json.dumps(dict(host=host)), encoding='utf-8')
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)
    return dict(host=host, saved=True)


def identity_guard(source):
    require_connection_config()
    return ("from pathlib import Path as _IdentityPath\n"
            "assert _IdentityPath('/proc/device-tree/serial-number').read_text().strip('\\0 \\n') == "
            + repr(PROFILE['serial']) + ", 'Vehicle serial mismatch; command cancelled'\n" + source)


def public(app):
    result = dict(PROFILE, host=saved_host(), app=app, profiles=list(PROFILES.values()))
    if PROFILE['id'] == 'backup':
        result['deployment_note'] = '此槽位不支持一键应用自动调参建议；可手动保存并下发参数版本。'
    return result


def html(blob):
    if PROFILE['id'] == 'backup':
        # The accepted backup workflow saves a manual map without auto planning.
        blob = blob.replace(b'id="autoPlan" type="checkbox" checked', b'id="autoPlan" type="checkbox"')
    tag = b'<script src="/vehicle-profile.js"></script>'
    closing = b'</body>' if b'</body>' in blob else b'</html>'
    return blob.replace(closing, tag + closing)


def script():
    return (HERE/'vehicle-profile.js').read_bytes()


def require_deploy_support():
    if PROFILE['id'] == 'backup':
        raise ValueError(public('tuning')['deployment_note'])
