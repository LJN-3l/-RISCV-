(async () => {
  const response = await fetch('/api/vehicle-profile', {cache: 'no-store'});
  if (!response.ok) throw Error('车辆槽位读取失败');
  const profile = await response.json();
  const bar = document.createElement('section');
  bar.id = 'vehicle-slot-bar';
  bar.style.cssText = 'position:relative;z-index:20;background:#173247;color:white;padding:14px 22px;margin-bottom:20px;border-radius:8px;font:14px/1.6 system-ui;grid-column:1/-1;';
  const title = document.createElement('strong');
  title.textContent = '当前车辆：' + profile.name + ' · 保存地址：' + (profile.host || '未设置');
  bar.append(title);
  const select = document.createElement('select');
  select.setAttribute('aria-label', '选择主力车或备用车');
  select.style.cssText = 'display:inline-block;width:auto;margin:0 18px;padding:7px 14px;border-radius:6px;background:white;color:#173247';
  for (const p of profile.profiles) {
    const option = document.createElement('option');
    option.value = p.id; option.textContent = p.name; select.append(option);
  }
  select.value = profile.id; bar.append(select);
  const detail = document.createElement('div'); detail.textContent = profile.summary; bar.append(detail);
  if (profile.deployment_note) {
    const note = document.createElement('div'); note.textContent = profile.deployment_note;
    note.style.cssText = 'font-size:12px;margin-top:5px;color:#ffe0a0'; bar.append(note);
  }
  const error = document.createElement('div'); error.style.color = '#ffccab'; bar.append(error);
  (profile.app === 'tuning' ? document.querySelector('main') : document.body).prepend(bar);
  document.title = profile.name + ' · ' + document.title;
  const host = document.querySelector('#host');
  if (host) {
    host.value = profile.host; host.readOnly = false;
    const save = document.createElement('button');
    save.type = 'button'; save.textContent = '保存此车地址';
    host.parentElement.append(save);
    save.onclick = async () => {
      save.disabled = true; error.textContent = '';
      try {
        const headers = {'Content-Type':'application/json'};
        if (profile.app === 'tuning') {
          const boot = await (await fetch('/api/bootstrap', {cache:'no-store'})).json();
          headers['X-Workbench-Token'] = boot.token;
        }
        const r = await fetch('/api/vehicle-address', {method:'POST', headers, body:JSON.stringify({host:host.value.trim()})});
        const result = await r.json();
        if (!r.ok) throw Error(result.error || '保存地址失败');
        profile.host = result.host;
        title.textContent = '当前车辆：' + profile.name + ' · 保存地址：' + result.host;
        error.textContent = '地址已保存。需要使用时点击连接；连接后仍核对车辆序列号。';
      } catch (e) {error.textContent = e.message;}
      finally {save.disabled = false;}
    };
  }
  const address = (p, app = profile.app) => location.pathname.startsWith('/duoia/')
    ? '/duoia/' + app + (p.id === 'backup' ? '/vehicles/backup/' : '/')
    : 'http://127.0.0.1:' + p[app + '_port'] + '/';
  const other = profile.app === 'mapping' ? 'tuning' : 'mapping';
  const link = document.createElement('a'); link.href = address(profile, other);
  link.textContent = other === 'tuning' ? '打开此车调参工作台 ↗' : '打开此车建图控制台 ↗';
  link.target = '_blank'; link.rel = 'noopener'; link.style.color = '#b9e2ff';
  bar.append(link);
  select.onchange = async () => {
    const next = profile.profiles.find(p => p.id === select.value);
    select.value = profile.id; error.textContent = '';
    if (!next || next.id === profile.id) return;
    select.disabled = true;
    try {
      const block = window.vehicleSwitchBlocked?.();
      if (block) throw Error(block);
      const status = await (await fetch(profile.app === 'mapping' ? '/api/remote/status' : '/api/state')).json();
      if (profile.app === 'mapping' && ['CONNECTING','MAPPING','SAVING','PLANNING','UPLOADING'].includes(status.phase))
        throw Error('请先结束当前车的建图或规划，再切换车辆。');
      location.assign(address(next));
    } catch (e) {error.textContent = e.message; select.disabled = false;}
  };
})().catch(e => {console.error(e);});
