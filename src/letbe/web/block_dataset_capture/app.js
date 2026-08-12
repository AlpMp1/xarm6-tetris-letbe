(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  let mode = 'raw';
  let statusInitialized = false;

  async function request(path, options = {}) {
    const response = await fetch(path, options);
    const payload = await response.json();
    if (!response.ok || !payload.ok) throw new Error(payload.message || payload.error_code || '请求失败');
    return payload;
  }
  function formBody(values) {
    return new URLSearchParams(Object.entries(values).map(([key, value]) => [key, String(value)]));
  }
  async function post(path, values) {
    return request(path, {method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:formBody(values)});
  }
  function setFeedback(message, success) {
    const node = $('feedback');
    node.textContent = message;
    node.className = 'feedback ' + (success ? 'success' : 'failure');
  }
  function bytes(value) {
    if (!Number.isFinite(value)) return '—';
    const units=['B','KiB','MiB','GiB','TiB']; let size=value,index=0;
    while(size>=1024&&index<units.length-1){size/=1024;index++;}
    return `${size.toFixed(index<3?0:1)} ${units[index]}`;
  }
  function updateCamera(camera) {
    if (!camera || !camera.verified) return;
    $('autoExposure').checked = camera.auto_exposure;
    $('exposure').value = camera.exposure;
    $('gain').value = camera.gain;
    $('autoWhiteBalance').checked = camera.auto_white_balance;
    $('whiteBalance').value = camera.white_balance;
    $('cameraVerified').textContent = '设备已回读';
  }
  async function pollStatus() {
    try {
      const {data} = await request('/api/status');
      $('connection').textContent='已连接'; $('connection').className='pill ready';
      $('readiness').textContent=data.readiness_message;
      $('readiness').className='readiness '+(data.ready?'ready':'waiting');
      $('saveImage').disabled=!data.ready;
      $('newFrames').textContent=data.new_frames;
      $('settleTime').textContent=`${Number(data.settle_elapsed_sec).toFixed(2)} s`;
      $('freeSpace').textContent=bytes(data.free_bytes);
      $('savedCount').textContent=`${data.saved_count} 张`;
      $('sourceTopic').textContent=data.image_topic;
      if(!statusInitialized){$('outputRoot').value=data.output_root;updateCamera(data.camera);statusInitialized=true;}
    } catch(error) {
      $('connection').textContent='连接中断'; $('connection').className='pill error';
      $('saveImage').disabled=true;
    }
  }
  function refreshPreview() {
    const stamp=Date.now();
    $('rawPreview').src=`/api/image/raw.jpg?t=${stamp}`;
    if(mode!=='raw') $('visionPreview').src=`/api/image/vision.jpg?t=${stamp}`;
  }
  async function selectMode(next, button) {
    try {
      await post('/api/preview',{mode:next}); mode=next;
      document.querySelectorAll('#previewModes button').forEach(item=>item.classList.toggle('active',item===button));
      const showVision=mode!=='raw'; $('visionFigure').hidden=!showVision;
      $('previewGrid').className='preview-grid '+(mode==='side_by_side'?'two':'one');
      $('rawPreview').closest('figure').hidden=mode==='vision';
    } catch(error){setFeedback(error.message,false);}
  }
  async function applyCamera() {
    try {
      const payload=await post('/api/camera/apply',{auto_exposure:$('autoExposure').checked,exposure:$('exposure').value,gain:$('gain').value,auto_white_balance:$('autoWhiteBalance').checked,white_balance:$('whiteBalance').value});
      statusInitialized=false; setFeedback(payload.message,true); await pollStatus();
    } catch(error){setFeedback(error.message,false);}
  }
  async function saveImage() {
    $('saveImage').disabled=true; setFeedback('正在写入并校验 PNG…',true);
    try {const payload=await post('/api/save',{note:$('note').value});setFeedback(payload.message,true);await loadRecent();await pollStatus();}
    catch(error){setFeedback(error.message,false);await pollStatus();}
  }
  async function applyRoot() {
    try {const payload=await post('/api/store/root',{root:$('outputRoot').value});setFeedback(payload.message,true);await loadRecent();statusInitialized=false;await pollStatus();}
    catch(error){setFeedback(error.message,false);}
  }
  async function trash(id, basename) {
    if(!confirm(`将 ${basename} 移入 .trash？`)) return;
    try {const payload=await post('/api/trash',{id});setFeedback(payload.message,true);await loadRecent();await pollStatus();}
    catch(error){setFeedback(error.message,false);}
  }
  async function loadRecent() {
    try {
      const {data}=await request('/api/recent'); const grid=$('recentGrid'); grid.replaceChildren();
      if(!data.items.length){grid.innerHTML='<p class="muted">还没有保存图片</p>';return;}
      data.items.forEach(item=>{const card=document.createElement('article');card.className='capture-card';
        const image=document.createElement('img');image.loading='lazy';image.src=`/api/capture/image?id=${item.id}&t=${Date.now()}`;
        const info=document.createElement('div'),title=document.createElement('strong'),time=document.createElement('small'),button=document.createElement('button');
        title.textContent=item.basename;time.textContent=item.note?`${item.captured_at} · ${item.note}`:item.captured_at;button.textContent='移入回收目录';button.onclick=()=>trash(item.id,item.basename);
        info.append(title,time,button);card.append(image,info);grid.append(card);});
    } catch(error){$('recentGrid').innerHTML=`<p class="muted">${error.message}</p>`;}
  }
  document.querySelectorAll('#previewModes button').forEach(button=>button.addEventListener('click',()=>selectMode(button.dataset.mode,button)));
  $('applyCamera').addEventListener('click',applyCamera);$('saveImage').addEventListener('click',saveImage);$('applyRoot').addEventListener('click',applyRoot);$('refreshRecent').addEventListener('click',loadRecent);
  $('autoExposure').addEventListener('change',()=>{$('exposure').disabled=$('autoExposure').checked;$('gain').disabled=$('autoExposure').checked;});
  $('autoWhiteBalance').addEventListener('change',()=>{$('whiteBalance').disabled=$('autoWhiteBalance').checked;});
  pollStatus();loadRecent();refreshPreview();setInterval(pollStatus,1000);setInterval(refreshPreview,220);
})();
