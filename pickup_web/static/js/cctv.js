/* 📹 픽업대 CCTV 탭 (관리자) — 서버 pickup/api/cctv.py
   - 경보: 관리자로 로그인해 있으면 어느 탭에서든 /api/cctv/admin-stream (fetch 로 읽는 SSE — Authorization 헤더가 필요해서
     EventSource 를 못 씀) 으로 받아 경보음 + 위쪽 알림. 브라우저 자동 재생 제한 때문에 "경보음 켜기"를 한 번 눌러야 소리가 남
   - 경보 카드 → 영상 재생 · 다운로드 · 판정 (정상 / 도난 / 오인식 → 서버가 기록하고 영상 삭제)
   - 칸 상태 · 기록, CCTV 가 끊겨 있으면 맨 위에 크게 "CCTV 연결 끊김 (도난 감지 꺼짐)"
   - 실시간 화면: <img> 는 헤더를 못 보내서 30초짜리 1회 티켓 주소로 MJPEG (탭을 볼 때만, 녹화 안 함)
   index.js 의 $, API, sess, isAdmin, toast, pad2, hhmm, escA, show 를 씀 */
const Cctv=(()=>{
  let data=null, viewing=false, active=false, ctl=null, soundOn=false, actx=null, renderT=null, loadT=null, openId=null;
  const blobs={};                       // alarm id + kind → object URL (헤더가 필요해서 fetch 로 받음)
  const VERDICT={normal:"정상",theft:"도난",false:"오인식"};
  const hms=t=>{const d=new Date(t*1000);return `${hhmm(t)}:${pad2(d.getSeconds())}`};
  const ymdhms=t=>{const d=new Date(t*1000);return `${d.getMonth()+1}/${d.getDate()} ${hms(t)}`};
  const auth=()=>sess?.token?{Authorization:"Bearer "+sess.token}:{};
  const esc=v=>escA(v);

  async function load(){
    try{const d=await API.j("/api/cctv/status");d._t=Date.now()/1000;data=d}catch(e){return}   // _t: 남은 초 계산용
    render();
  }
  const loadSoon=()=>{clearTimeout(loadT);loadT=setTimeout(load,250)};

  /* ---------------- 그리기 */
  function render(){
    if(!data) return;
    const b=$("#cctvBadge");b.hidden=!data.open_alarms;b.textContent=data.open_alarms||"";
    if(!viewing) return;
    const off=$("#ccOffline");off.hidden=data.connected;
    if(!data.connected){
      const why=!data.token_set?"CCTV 토큰이 없어요 — pickup_web/.env 에 PICKUP_CCTV_TOKEN (cctv/README.md)"
        :data.disconnected_at?`${ymdhms(data.disconnected_at)}부터 끊김 · 주문 · QR 수령은 그대로 돼요 (칸은 수령 때 바로 비움)`
        :"CCTV 프로세스가 아직 연결되지 않았어요 (cctv/README.md 실행 순서)";
      off.innerHTML=`📵 CCTV 연결 끊김 (도난 감지 꺼짐)<small>${esc(why)}</small>`;
    }
    const c=data.config;
    $("#ccSub").textContent=`QR 허가 ${c.auth_sec}초 · 의심 ${c.suspect_sec}초 뒤 경보 · 착오 ${c.mistake_enabled?c.mistake_sec+"초":"꺼짐"} · 경보 영상 ${c.pre_sec}+${c.post_sec}초, ${c.keep_hours}시간 보관`;
    $("#ccPerson").textContent=data.connected?(data.person?"🧍 사람 있음":"사람 없음"):"";
    const now=data.now+(Date.now()/1000-data._t);
    $("#ccSlots").innerHTML=data.slots.map(s=>{
      const left=s.suspect_left!=null?Math.max(0,Math.ceil(s.suspect_left-(now-data.now)))
        :s.auth_left!=null?Math.max(0,Math.ceil(s.auth_left-(now-data.now))):null;
      const cam=!data.connected?"끊김":s.filled==null?"모름":s.filled?"있음":"비었음";
      return `<div class="cc-slot ${s.state}"><h4>${s.slot}번 칸 <small style="display:inline">${s.slot===1?"왼쪽":"오른쪽"}</small></h4>
        <div class="cs-st">${esc(s.state_text)}${left!=null?` · ${left}초`:""}</div>
        <small>${s.code?`주문 ${esc(s.code)}`:"배정된 주문 없음"} · 카메라: ${cam}</small>
        ${s.check?`<small class="cs-check">⚠ 확인 필요: ${esc(s.check)}</small>`:""}
        ${s.order_id!=null||s.check?`<div class="mini"><button data-clear="${s.slot}" title="CCTV 가 놓쳤을 때 등 — 장부에서 칸을 비움">칸 비우기</button></div>`:""}</div>`}).join("");
    $("#ccQueue").textContent=data.queue.length?`칸 배정 대기: ${data.queue.join(", ")}`:"";
    $("#ccAlarms").innerHTML=data.alarms.length?data.alarms.map(a=>{
      const img=a.photo?blobs[a.id+"photo"]:null;
      if(a.photo&&!img) fetchBlob(a.id,"photo").then(u=>{if(u) render()});
      return `<button class="cc-alarm ${a.status}" data-alarm="${a.id}">
        ${img?`<img class="ca-img" src="${img}" alt="">`:`<span class="ca-img">${a.status==="open"?"🚨":"🗂"}</span>`}
        <span><b>${a.slot}번 칸 ${esc(a.code||"")} · ${a.kind==="mistake"?"착오":"QR 없이 가져감"}</b>
        <small>${ymdhms(a.empty_at)} 비었음 · ${a.status==="open"?`관리자 확인 요청${a.video?" · 영상 있음":" · 영상 기다리는 중"}`
          :`판정: ${VERDICT[a.verdict]||a.verdict} (${esc(a.judged_by||"")})`}${a.clip_expired?" · 영상 보관 시간 지남":""}</small></span></button>`}).join("")
      :`<div class="empty">경보가 없어요</div>`;
    const LV={alarm:"error",suspect:"warn",mistake:"warn",check:"warn",offline:"error",staff_clear:"info",verdict:"info"};
    $("#ccLog").innerHTML=data.log.length?data.log.map(l=>`<li><span class="lv ${LV[l.kind]||"info"}"></span><time>${ymdhms(l.t)}</time><span>${esc(l.text)}</span></li>`).join("")
      :`<li class="empty">아직 기록이 없어요</li>`;
  }

  async function fetchBlob(id,kind){
    const k=id+kind;if(blobs[k]!==undefined) return blobs[k];
    blobs[k]=null;
    try{const r=await fetch(`/api/cctv/alarm/${id}/${kind}`,{headers:auth()});
      if(!r.ok){delete blobs[k];return null}
      blobs[k]=URL.createObjectURL(await r.blob());return blobs[k]}
    catch{delete blobs[k];return null}
  }
  function dropBlobs(id){for(const kind of ["photo","video"]){const u=blobs[id+kind];if(u) URL.revokeObjectURL(u);delete blobs[id+kind]}}

  /* ---------------- 경보 카드 → 영상 · 판정 */
  async function openAlarm(id){
    const a=(data?.alarms||[]).find(x=>x.id===id);if(!a) return;
    const sheet=$("#ccSheet");
    sheet.innerHTML=`<div class="st-title">🚨 ${a.slot}번 칸 ${esc(a.code||"")}</div>
      <div class="st-msg">${ymdhms(a.empty_at)}에 칸이 비었어요 · ${a.status==="open"?"관리자 확인 요청":"판정: "+(VERDICT[a.verdict]||a.verdict)}</div>
      <div id="ccMedia"><div class="empty">영상을 불러오는 중…</div></div>
      ${a.status==="open"?`<div class="cc-verdict"><button class="btn" data-v="normal">정상</button>
        <button class="btn warn" data-v="theft">도난</button><button class="btn ghost" data-v="false">오인식</button></div>
        <p class="pk-hint" style="margin-top:8px">판정하면 기록이 남고 영상은 바로 지워져요 (필요하면 먼저 다운로드)</p>`:""}
      <button class="btn ghost" style="width:100%;margin-top:10px" id="ccClose">닫기</button>`;
    $("#ccOv").classList.add("on");
    const [v,p]=await Promise.all([a.video?fetchBlob(a.id,"video"):null,a.photo?fetchBlob(a.id,"photo"):null]);
    const name=`cctv_${a.slot}번칸_${a.id.slice(0,6)}`;
    const m=$("#ccMedia");if(!m) return;
    m.innerHTML=v?`<video class="cc-video" src="${v}" controls autoplay muted playsinline></video>
        <a class="btn sm" style="margin-top:8px" href="${v}" download="${name}.mp4">⬇ 영상 다운로드</a>`
      :p?`<img class="cc-video" src="${p}" alt="경보 사진"><p class="pk-hint">${a.status==="open"?"영상을 아직 받는 중이거나 만들지 못했어요 (사진만)":"영상 없음"}</p>`
      :`<div class="empty">${a.status==="open"?"영상을 아직 받는 중이에요 (CCTV 가 연결돼 있으면 몇 초 뒤 다시 열어 보세요)":"영상이 지워졌어요"}</div>`;
    if(p&&v) m.insertAdjacentHTML("beforeend",` <a class="btn sm ghost" style="margin-top:8px" href="${p}" download="${name}.jpg">⬇ 사진</a>`);
  }
  $("#ccOv").addEventListener("click",async e=>{
    if(e.target.id==="ccOv"||e.target.id==="ccClose"){$("#ccOv").classList.remove("on");return}
    const b=e.target.closest("[data-v]");if(!b) return;
    const open=openId;if(!open) return;
    try{await API.post(`/api/cctv/alarm/${open}/verdict`,{verdict:b.dataset.v});dropBlobs(open);
      toast(`판정: ${VERDICT[b.dataset.v]} — 기록하고 영상을 지웠어요`);$("#ccOv").classList.remove("on");load()}
    catch(err){toast(err.message)}
  });
  $("#ccAlarms").addEventListener("click",e=>{const b=e.target.closest("[data-alarm]");if(b){openId=b.dataset.alarm;openAlarm(openId)}});
  $("#ccSlots").addEventListener("click",async e=>{
    const b=e.target.closest("[data-clear]");if(!b) return;
    try{await API.post(`/api/cctv/slot/${b.dataset.clear}/clear`);toast(`${b.dataset.clear}번 칸을 비웠어요`);load()}catch(err){toast(err.message)}
  });

  /* ---------------- 경보음 (WebAudio, 파일 없음) */
  function beep(times=3){
    if(!soundOn||!actx) return;
    const t0=actx.currentTime;
    for(let i=0;i<times;i++) for(const [f,dt] of [[880,0],[660,.22]]){
      const o=actx.createOscillator(),g=actx.createGain();o.type="square";o.frequency.value=f;
      const s=t0+i*.6+dt;g.gain.setValueAtTime(.0001,s);g.gain.exponentialRampToValueAtTime(.25,s+.02);g.gain.exponentialRampToValueAtTime(.0001,s+.2);
      o.connect(g).connect(actx.destination);o.start(s);o.stop(s+.21)}
  }
  $("#ccSound").addEventListener("click",async()=>{
    try{actx=actx||new (window.AudioContext||window.webkitAudioContext)();await actx.resume();soundOn=true;
      $("#ccSound").textContent="🔔 경보음 켜짐";$("#ccSound").classList.add("on");beep(1)}
    catch{toast("이 브라우저에서 소리를 켤 수 없어요")}
  });

  function onAlarm(a){
    beep(3);
    const t=$("#ccToast");t.hidden=false;t.textContent=`🚨 ${a.slot}번 칸 ${a.code||""} — QR 없이 가져감 (눌러서 확인)`;
    t.onclick=()=>{t.hidden=true;show("cctv");openId=a.id;load().then(()=>openAlarm(a.id))};
    clearTimeout(t._h);t._h=setTimeout(()=>{t.hidden=true},60000);
    load();
  }

  /* ---------------- 관리자 SSE (fetch) */
  async function stream(){
    while(active){
      ctl=new AbortController();
      try{
        const r=await fetch("/api/cctv/admin-stream",{headers:auth(),signal:ctl.signal});
        if(r.status===401||r.status===403){active=false;break}
        if(!r.ok||!r.body) throw new Error(r.status);
        const rd=r.body.getReader(),dec=new TextDecoder();let buf="";
        load();
        for(;;){
          const {value,done}=await rd.read();if(done) break;
          buf+=dec.decode(value,{stream:true});
          let i;while((i=buf.indexOf("\n\n"))>=0){
            const chunk=buf.slice(0,i);buf=buf.slice(i+2);
            let ev="message",d="";
            for(const line of chunk.split("\n")){if(line.startsWith("event:")) ev=line.slice(6).trim();else if(line.startsWith("data:")) d+=line.slice(5).trim()}
            if(ev==="alarm"){try{onAlarm(JSON.parse(d).alarm)}catch{}}
            else if(ev==="changed") loadSoon();
          }
        }
      }catch(e){if(!active) break}
      if(active) await new Promise(r=>setTimeout(r,3000));
    }
  }
  function session(isAdm){
    if(isAdm&&!active){active=true;stream()}
    else if(!isAdm&&active){active=false;ctl?.abort();data=null;$("#cctvBadge").hidden=true}
  }

  /* ---------------- 실시간 화면 (탭을 볼 때만) */
  async function startLive(){
    const img=$("#ccLive");
    try{const d=await API.post("/api/cctv/live-ticket");if(viewing) img.src=d.url}catch{}
  }
  $("#ccLive").addEventListener("error",()=>{if(viewing) setTimeout(()=>{if(viewing) startLive()},3000)});

  function open(){
    viewing=true;load();startLive();
    clearInterval(renderT);renderT=setInterval(()=>{if(data) render()},1000);   // 남은 초 표시
  }
  function close(){
    if(!viewing) return;
    viewing=false;clearInterval(renderT);
    const img=$("#ccLive");img.removeAttribute("src");   // MJPEG 연결 끊기 → CCTV 도 화면 보내기를 멈춤
  }
  session(isAdmin());
  return {open,close,session,load};
})();
