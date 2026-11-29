import {createScene} from '/scene.js';
import {player,eventName,resultText,confirmedDiceValue,roles,outcomes} from '/player.js';
import {stageControls} from '/controls.js';
const $=id=>document.getElementById(id);
let scene, snapshot, networkOK=false;
try{scene=createScene($('scene'))}catch(e){$('sceneMessage').textContent='此浏览器未能启动 WebGL，可继续查看位置读数。';console.error(e)}
const fmt=n=>Number.isFinite(n)?Math.round(n*1000).toString():'—';
const age=(now,t)=>{if(!Number.isFinite(t))return '—';const s=Math.max(0,Math.round(now-t));if(s<60)return s+' 秒前';if(s<3600)return Math.floor(s/60)+' 分钟前';if(s<86400)return Math.floor(s/3600)+' 小时前';return Math.floor(s/86400)+' 天前'};
const side=s=>({left:'左臂',right:'右臂',both:'双臂'}[s]||'—');
function cell(tag,content){const e=document.createElement(tag);e.textContent=content;return e}
function row(name,c,p){const tr=document.createElement('tr'),td=cell('td',name),dot=document.createElement('i');dot.className='dot '+c;td.prepend(dot);tr.append(td);for(let i=0;i<3;i++)tr.append(cell('td',fmt(p?.[i])));return tr}
function draw(s){snapshot=s;networkOK=true;
  controls.update(s);
  $('clock').textContent=new Date(s.now*1000).toLocaleTimeString('zh-CN',{hour12:false});
  const hist=Boolean(s.historical),st=s.stage,active=Boolean(st?.active),showStage=Boolean(st)&&(active||hist);
  $('connection').className='status'+(!hist&&s.connected?' live':'');
  $('connection').lastChild.textContent=hist?' 历史回放':s.connected?' ROS 在线':' 反馈中断';
  if(scene){
    scene.update(s);
    $('sceneMessage').textContent=hist?(s.loading?'正在读取历史阶段':s.frameSource==='planned'?'规划轨迹预演':s.frameSource==='measured'?'历史关节反馈':'本时刻没有关节记录'):
      (s.connected?'':(s.arms.left?'关节反馈已过期，保留最后一帧':'等待关节反馈')+' · '+s.sensor);
  }
  $('stageflag').className='pill'+(active?' active':'');$('stageflag').textContent=hist?'回放':active?'运行中':'空闲';
  $('stageName').textContent=showStage?st.name:hist?'读取阶段记录':'当前无运行阶段';
  $('step').textContent=showStage?(eventName(st)||'启动中'):'—';$('arm').textContent=showStage?side(st.arm):'—';
  const badge=$('step');
  const candidate=st?.candidate||(st?.phase==='solving'?st.pose:null);
  badge.dataset.kind=!showStage?'':st.error?'rejected':candidate?.role||
    (st.step?.startsWith('perception.')?'recognition':st.step?.startsWith('motion.plan_')?'planned':st.step?'feedback':'');
  $('mode').textContent=s.mode==null?'—':String(s.mode)+(s.ready?' · Ready':' · 未就绪');
  $('stageDetail').textContent=st?[showStage?st.operation:'上次 · '+st.name+' · '+(outcomes[st.outcome]||st.outcome),resultText(st)||st.message].filter(Boolean).join(' · '):'';
  const isCase = /^case[1-6]$/.test(st?.task || '');
  const dice = (isCase && st.read_attempt?.data) || st?.dice_result;
  $('diceCard').hidden = !dice;
  if (dice) {
    const value = isCase ? confirmedDiceValue(st) : null;
    $('diceValues').textContent = isCase ? (Number.isInteger(value) ? String(value) : '等待确认白骰点数') :
      dice.dice?.map(d => d.value ?? '未读出').join('、') || '未读出';
    $('diceStatus').textContent = [
      isCase ? (active ? '评测进行中' : st.result?.cup_held_raised ? '骰盅保持抬起' :
        '评测' + (outcomes[st.outcome] || '已结束')) :
      dice.cup_replaced ? '已盖回原位' : dice.awaiting_replace ? '骰盅保持抬起，可运行阶段 05 重新定位并罩骰' :
        active ? '读点结果已记录，等待盖回' : '尚未完成盖回',
      dice.read_error?.message,
      dice.position_error ? '白骰三维位置未刷新' : ''
    ].filter(Boolean).join(' · ');
    const img = $('diceImage');
    const src = dice.observation_id ? '/api/stage-image/' + encodeURIComponent(st.operation) +
      '/' + encodeURIComponent(dice.observation_id) : '';
    img.hidden = !src;
    if (src && img.getAttribute('src') !== src) img.src = src;
    if (!src) img.removeAttribute('src');
  }
  const rows=[];for(const [k,n] of [['left','左爪 TCP'],['right','右爪 TCP']])rows.push(row(n,k,s.arms[k]?.tcp.slice(0,3).map(r=>r[3])));
  for(const [k,n] of [['cup','骰盅中心'],['die','白骰表面']])rows.push(row(n,k,s.objects[k]?.point));
  for(const t of s.targets.filter(t=>!t.ghost)){
    const name=(roles[t.role]||'目标')+({entry:' · 进近',closing:' · 闭爪'}[t.tip]||'');
    rows.push(row(name,t.role==='planned'?'target':t.role,t.point||t.matrix.slice(0,3).map(r=>r[3])));
  }
  if(!s.targets.length)rows.push(row('目标','target'));
  if(!hist)rows.push(row('结算区中心','zone',s.zone&&[s.zone.x,s.zone.y,s.zone.z].map(v=>v/1000)));
  $('coords').replaceChildren(...rows);
  const pose=st?.candidate||(st?.phase==='solving'?st.pose:null);
  $('targetNote').textContent=pose?'绕杯轴 '+Number(pose.angle_deg).toFixed(1)+'°':s.target_status==='requested'?'抓取基准点已请求，等待求解。':'';
  $('zoneInfo').textContent=s.zone?'长 '+s.zone.length+' × 宽 '+s.zone.width+' mm · Z '+s.zone.z+' mm':'尚未设置';
  for(const k of ['left','right']){const a=s.arms[k],btn=$('focus-'+k);btn.disabled=!a;
    if(a){const p=a.jaws[0][1],q=a.jaws[1][1];btn.textContent=side(k)+' · 指尖间距 '+fmt(Math.hypot(...p.map((v,i)=>v-q[i])))+' mm ↗'}}
  const obs=[];for(const [k,n] of [['cup','骰盅'],['die','白骰']]){const o=s.objects[k],e=document.createElement('div');e.className='obs';
    e.append(cell('b',n),cell('span',s.notes[k]?(o?'保留上次观测':'未定位'):(o?o.source+(s.now-o.stamp>30?' · 历史位置':''):'未定位')),cell('small',o?age(s.now,o.stamp):'—'));obs.push(e);
    if(s.notes[k]){const msg=cell('div',s.notes[k]);msg.className='note';obs.push(msg)}}
  $('observations').replaceChildren(...obs);$('locate').disabled=hist||!s.connected;$('locate').textContent=s.locating?'定位中…':'更新物体定位';$('locate').title='获取一帧新的骰盅与白骰深度定位';
}
let traceRun, shownPose=-1, nextPoseAt=0;
function drawLive(s){
  const st=s.stage, poses=s.targets.filter(t=>t.tip==='closing');
  if(traceRun!==st?.operation){
    traceRun=st?.operation;shownPose=st?.active?-1:poses.length-1;nextPoseAt=0;
  }
  if(!poses.length){shownPose=-1;nextPoseAt=0}
  if(poses.length && shownPose<poses.length-1 && performance.now()>=nextPoseAt){
    shownPose++;nextPoseAt=performance.now()+320;
  }
  if(shownPose>=0 && poses[shownPose] && (shownPose<poses.length-1 || performance.now()<nextPoseAt)){
    const pose=poses[shownPose];
    s={...s,stage:{...st,phase:'solving',pose,candidate:pose,step:'motion.plan_cup'},
      targets:s.targets.filter(t=>t.sequence<=shownPose).map(t=>({...t,ghost:t.sequence!==shownPose}))};
  }
  draw(s);
}
async function getLive(){
  try{
    const res=await fetch('/api/state',{cache:'no-store',signal:AbortSignal.timeout(3000)});
    if(!res.ok)throw Error();
    const data=await res.json();if(!historical())drawLive(data);
  }catch(e){if(historical())return;networkOK=false;controls.offline();$('connection').className='status';
    $('connection').lastChild.textContent=' 服务断开';$('locate').disabled=true;if(scene)$('sceneMessage').textContent='连接中断，保留最后一帧'}
}
async function refresh(){if(!historical())await getLive();setTimeout(refresh,document.hidden?1800:250)}
async function post(path,data){const res=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const obj=await res.json();if(!res.ok)throw Object.assign(Error(obj.error||'请求失败'),{status:res.status});return obj}
document.querySelectorAll('[data-view]').forEach(btn=>btn.onclick=()=>{scene?.fit(btn.dataset.view);document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',b===btn?'true':'false'))});
for(const k of ['left','right'])$('focus-'+k).onclick=()=>{const a=snapshot?.arms[k];if(a){scene?.focus(a);document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed','false'))}};
$('fit').onclick=()=>scene?.fit();$('plus').onclick=()=>scene?.zoom(.8);$('minus').onclick=()=>scene?.zoom(1.25);
let lastLocate=0, submitting=false;
async function locate(){if(historical()||!networkOK||submitting||$('locate').disabled)return;submitting=true;lastLocate=Date.now();$('locate').disabled=true;
  try{await post('/api/locate',{});$('actionNote').textContent=''}catch(e){$('actionNote').textContent=e.message}finally{submitting=false}}
$('locate').onclick=locate;
setInterval(()=>{if($('autoLocate').checked&&!document.hidden&&Date.now()-lastLocate>=30000)locate()},1000);
const fields={x:'中心 X',y:'中心 Y',z:'中心 Z',length:'长（X）',width:'宽（Y）'};
for(const [id,title] of Object.entries(fields)){const l=cell('label',title),input=document.createElement('input');input.name=id;input.type='number';input.step='any';input.required=true;if(id==='length'||id==='width')input.min='.001';l.append(input);$('fields').append(l)}
$('edit').onclick=()=>{for(const k of Object.keys(fields))$('zoneForm').elements.namedItem(k).value=snapshot?.zone?.[k]??'';$('formError').textContent='';$('dialog').showModal()};
$('cancel').onclick=()=>$('dialog').close();
$('zoneForm').onsubmit=async e=>{e.preventDefault();if(historical())return;const data=Object.fromEntries([...new FormData(e.target)].map(([k,v])=>[k,Number(v)]));try{await post('/api/zone',data);$('dialog').close()}catch(err){$('formError').textContent=err.message}};
const controls=stageControls(post);
const historical=player(draw,getLive);
refresh();
