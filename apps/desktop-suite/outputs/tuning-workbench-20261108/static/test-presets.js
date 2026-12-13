// Separate test-only mission switches from the tuning model and saved PID values.
let testPresetLoaded=false,testPresetBusy=false;
const waitSeconds=$('#traffic-test-seconds'),timeoutCheck=$('#traffic-test-timeout');
async function testPresetRequest(save){
 if(testPresetBusy)return;testPresetBusy=true;
 const adjustable=!waitSeconds.disabled;
 $('#test-preset-read').disabled=true;$('#test-preset-save').disabled=true;
 timeoutCheck.disabled=true;waitSeconds.disabled=true;
 try{
  const data=save?{enabled:timeoutCheck.checked}:{};
  if(save && adjustable){
   const seconds=waitSeconds.valueAsNumber;
   if(!Number.isFinite(seconds)||seconds<0)throw new Error('请输入非负的等待秒数。');
   data.seconds=seconds;
  }
  const r=await api('/api/test-presets',data);
  timeoutCheck.checked=r.presets.traffic_wait_timeout_enabled;testPresetLoaded=true;
  waitSeconds.value=r.presets.traffic_wait_timeout_s ?? 10;
  waitSeconds.disabled=r.presets.traffic_wait_timeout_s==null;
  $('#test-preset-status').textContent=(r.saved?'已保存，下次启动生效。':'已读取车载预设。')+(timeoutCheck.checked?'最长等待 '+waitSeconds.value+' 秒，提前确认绿灯即可放行。':'停车后等待绿灯。');
  if(save)toast('测试预设已保存；未启动车辆');
 }catch(e){waitSeconds.disabled=!adjustable;$('#test-preset-status').textContent=e.message;toast(e.message)}
 finally{testPresetBusy=false;timeoutCheck.disabled=!testPresetLoaded;$('#test-preset-read').disabled=false;$('#test-preset-save').disabled=!testPresetLoaded}
}
$('#test-preset-read').onclick=()=>testPresetRequest(false);
$('#test-preset-save').onclick=()=>testPresetRequest(true);
waitSeconds.oninput=timeoutCheck.onchange=()=>{$('#test-preset-status').textContent='有未保存的更改，点击“保存测试预设”。'};
