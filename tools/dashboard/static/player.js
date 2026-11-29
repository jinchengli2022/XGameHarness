const $=id=>document.getElementById(id);
export const steps={'perception.locate_object':'物体定位','motion.plan_cup':'抓取规划','motion.execute':'执行轨迹',
  'gripper.command':'夹爪指令','cup.settle':'等待骰盅自然落下','motion.plan_home':'复位规划','motion.plan_linear':'直线规划','observation.capture':'拍照',
  'perception.recognize_dice':'点数识别','motion.plan_cover':'罩骰规划','motion.plan_center_cup':'移盅规划',
  'motion.plan_side_regrasp':'抬高复位后重抓规划','motion.plan_two_joint_shake':'摇盅规划',
  'motion.plan_reveal_cup':'同步上抬、侧移与侧倾规划','motion.plan_replace_cup':'连续返回盖盅规划',
  'case2.read_dice':'白骰读点','case3.read_dice':'白骰读点','case4.read_dice':'白骰读点','case6.read_white_die':'白骰筛选与读点',
  'case4.flip':'倒扣骰盅','case4.challenge':'摇骰计分', 'case4.decision':'累计点数决策',
  'case3.decision':'累计点数决策','case5.decision':'累计点数决策','case6.decision':'累计点数决策',
  'case5.read_white_die':'读取保存的开盅画面','case5.wait_die':'等待白骰位置稳定（历史流程）',
  'case5.wait_cup':'等待骰盅移动（历史流程）','case5.wait_cup_stable':'连续检测骰盅位置稳定',
  'case5.reset_arm':'当前手臂复位',
  'case.prepare_mode':'准备机器人控制模式'};
export const outcomes={started:'阶段开始',running:'进行中',solving:'求解中',planned:'规划通过',completed:'已结束',
  succeeded:'已完成',observed:'已观测',rejected:'已拒绝',failed:'失败',unknown:'结果待核对',ended:'已退出',placeholder:'待实现'};
export const roles={requested:'请求点',rejected:'候选未通过',feasible:'可行候选',selected:'求解选定',entry:'规划进近',planned:'规划终点'};
const objects={white_die:'白骰',dice_cup:'骰盅'};
const feedback={close_not_fully_reached:'闭爪命令完成，未到全闭位置',closed_reached:'到达全闭位置',open_reached:'张爪到位'};
const completions={close_command_completed:'闭爪命令完成',cover_motion_completed:'罩骰动作完成',coupled_shake_completed:'摇盅动作完成',
  dice_read_and_recovered:'已读点并盖回',cup_recovered_read_unknown:'已盖回，点数未读出',
  dice_read_cup_raised:'已读点，骰盅保持抬起',cup_raised_read_unknown:'骰盅保持抬起，点数未读出',
  cup_replaced_at_die:'已罩住本次定位的白骰',cup_replaced_and_regrasped:'罩骰与二次闭爪完成'};
export function eventName(e){
  if(e.outcome)return '阶段结束 · '+(outcomes[e.outcome]||e.outcome);
  if(e.step==='case.action')return e.current_action;
  if(e.completion)return completions[e.completion]||e.completion;
  const c=e.candidate||(e.phase==='solving'?e.pose:null);
  if(c)return [roles[c.role],c.attempt?'#'+c.attempt:'',Number(c.angle_deg).toFixed(1)+'°'].filter(Boolean).join(' ');
  return [steps[e.step]||e.step,e.step==='perception.locate_object'?objects[e.object]:null,outcomes[e.phase]||e.phase].filter(Boolean).join(' · ');
}
export function confirmedDiceValue(e){
  if (Number.isInteger(e.result?.dice_value)) return e.result.dice_value;
  if (e.result?.roll_values?.length) return e.result.roll_values.at(-1);
  if ('dice_value' in e) return e.dice_value;
  const attempt = e.read_attempt;
  if (attempt) {
    if (attempt.outcome !== 'certain') return null;
    return attempt.selection?.matched_value ?? attempt.data?.dice?.[0]?.value ?? null;
  }
  return Number.isInteger(e.dice_value) ? e.dice_value : null;
}
export function resultText(e){
  const data=e.details||{}, result=e.result||{}, parts=[];
  const dice = e.dice_result?.dice || data.dice;
  if(/^case[1-6]$/.test(e.task||'')){
    const value=confirmedDiceValue(e);
    if(Number.isInteger(value))parts.push('白骰点数 '+value);
  }else if(dice)parts.push('点数 '+(dice.map(d=>d.value??'未读出').join('、')||'未读出'));
  const grip=result.gripper_status||data.gripper_status;
  if(grip)parts.push(feedback[grip]||grip);
  if(result.completion)parts.push(completions[result.completion]||result.completion);
  if(Number.isInteger(result.final_total))parts.push('总分 '+result.final_total);
  else if(Number.isInteger(result.dice_value)&&!/^case[1-6]$/.test(e.task||''))parts.push('白骰点数 '+result.dice_value);
  if(Number.isInteger(e.cumulative_total)) {
    if(e.roll_number)parts.push('第 '+e.roll_number+' 轮');
    parts.push('累计 '+e.cumulative_total);
    if(e.decision_reason)parts.push(e.decision_reason);
  }
  if(data.motion_complete)parts.push('控制器报告轨迹完成');
  if(result.grasp_check==='not_performed')parts.push('未验证实物夹持');
  if(e.error)parts.push([e.error.code,e.error.message].filter(Boolean).join(' · '));
  return parts.join(' · ');
}

function stageReference(stage, record) {
  const directory = '/home/xr/code/harness/.build/stages/' + stage.operation;
  const url = new URL('/api/history/' + encodeURIComponent(stage.operation), location.origin);
  const lines = ['阶段：' + stage.name, '运行编号：' + stage.operation];
  if (stage.arm) lines.push('手臂：' + stage.arm);
  if (stage.outcome) lines.push('运行结果：' + stage.outcome);
  if (stage.error) lines.push('错误：' + [stage.error.code, stage.error.message].filter(Boolean).join(' · '));
  lines.push('机械臂主机记录目录：' + directory + '/', '回放数据（当前浏览器地址）：' + url.href);
  if (stage.console_log) lines.push('网页终端日志：' + stage.console_log);
  for (const operation of stage.phase_operations || []) {
    lines.push('子阶段记录目录：/home/xr/code/harness/.build/stages/' + operation + '/');
  }
  if (record?.journal) lines.push('事件记录：' + directory + '/events.jsonl');
  if (record?.frame_source === 'measured') lines.push('关节反馈：' + directory + '/joints.jsonl');
  if (!stage.phase_operations?.length && record?.events.some(event => event.request && event.phase && !['running', 'solving'].includes(event.phase))) {
    lines.push('请求记录目录：' + directory + '/requests/');
  }
  const requests = new Set();
  for (const event of record?.events || []) {
    if (event.request && event.error && /^[a-zA-Z0-9][a-zA-Z0-9_-]{0,79}$/.test(event.request)) {
      const source = event.record_operation || stage.operation;
      requests.add('/home/xr/code/harness/.build/stages/' + source + '/requests/' + event.request + '.json');
    }
  }
  for (const path of requests) lines.push('错误请求记录：' + path);
  return lines.join('\n');
}

function indexAt(values,t,get){
  let lo=0,hi=values.length;
  while(lo<hi){const m=(lo+hi)>>>1;if(get(values[m])<=t)lo=m+1;else hi=m}
  return lo-1;
}
export function prepare(record){
  let offset=0, observations={},targets=[],diceResult=null,caseProgress={};
  return record.events.map((e,i,all)=>{
    observations={...observations,...e.observations};
    if(e.targets)targets=e.targets;
    if(e.dice_result)diceResult=e.dice_result;
    for(const key of ['roll_number','dice_value','cumulative_total','decision','decision_reason','read_attempt','current_action','next_action']) {
      if(key in e)caseProgress={...caseProgress,[key]:e[key]};
    }
    const time=offset;
    // Hold even coincident solver events long enough to inspect. Long idle gaps are shortened.
    if(i+1<all.length)offset+=Math.max(.85,Math.min(12,all[i+1].time-e.time));
    return {time,event:e,observations,targets,diceResult,caseProgress};
  });
}
export function sample(record,track,t){
  const i=Math.max(0,indexAt(track,t,s=>s.time)), step=track[i], after=track[i+1], e=step.event;
  const stamp=after?e.time+(after.event.time-e.time)*(t-step.time)/(after.time-step.time):e.time;
  const frame=record.frames[indexAt(record.frames,stamp,f=>f.time)];
  return {i,now:stamp,historical:true,frameSource:frame?record.frame_source:null,mode:frame?.mode,ready:frame?.ready,
    stage:{...record.stage,...step.caseProgress,...e,step:e.step,phase:e.phase,active:false,outcome:e.outcome,error:e.error,dice_result:step.diceResult},
    arms:frame?.arms||{},objects:step.observations,targets:step.targets,target_status:null,notes:{},zone:null};
}
export function player(draw, returnLive){
  const select=$('runSelect'),play=$('play'),seek=$('seek'),list=$('eventSelect'),note=$('recordNote');
  let record,track=[],pos=0,playing=false,lastTick=0,token=0;
  const copyButton = $('copyRun'), copyStatus = $('copyStatus'), copyText = $('copyText');
  let stagesById = new Map(), selectedStage = null;
  const selected=()=>Boolean(select.value);

  copyButton.onclick = async () => {
    const stage = record?.stage || selectedStage;
    if (!stage || stage.operation !== select.value) return;
    const generation = token;
    const text = stageReference(stage, record);
    try {
      await navigator.clipboard.writeText(text);
    } catch {
      if (generation !== token) return;
      copyText.value = text;
      copyText.hidden = false;
      copyText.focus();
      copyText.select();
      let copied = false;
      try { copied = document.execCommand('copy'); } catch {}
      if (!copied) {
        copyStatus.textContent = '请复制下方已选中的文字。';
        return;
      }
      copyButton.focus();
    }
    if (generation === token) {
      copyText.hidden = true;
      copyStatus.textContent = '已复制阶段记录';
    }
  };

  function show(){
    const s=sample(record,track,pos);
    draw(s);list.value=String(s.i);seek.value=String(pos);
    $('elapsed').textContent='+'+(s.now-track[0].event.time).toFixed(1)+' s';
    $('previous').disabled=s.i===0&&pos===0;$('next').disabled=s.i===track.length-1;
    play.textContent=playing?'暂停':pos===track.at(-1).time?'重播':'播放';
  }
  function jump(t){if(!record)return;playing=false;pos=t;show()}
  function tick(now){
    if(!playing)return;
    if(now-lastTick<90){requestAnimationFrame(tick);return}
    pos=Math.min(track.at(-1).time,pos+(now-lastTick)/1000);lastTick=now;
    if(pos===track.at(-1).time)playing=false;
    show();if(playing)requestAnimationFrame(tick);
  }
  play.onclick=()=>{if(!record)return;if(playing){playing=false;show();return}
    if(pos>=track.at(-1).time)pos=0;playing=true;lastTick=performance.now();show();requestAnimationFrame(tick)};
  seek.oninput=()=>jump(Number(seek.value));
  list.onchange=()=>jump(track[Number(list.value)].time);
  $('previous').onclick=()=>jump(track[Math.max(0,Number(list.value)-1)].time);
  $('next').onclick=()=>jump(track[Math.min(track.length-1,Number(list.value)+1)].time);
  select.onchange=async()=>{
    const id=select.value, generation=++token;
    playing=false;record=null;note.textContent='';$('playback').hidden=true;
    selectedStage = stagesById.get(id);
    copyButton.disabled = !selectedStage;
    copyStatus.textContent = '';
    copyText.hidden = true;
    copyText.value = '';
    $('edit').disabled=$('autoLocate').disabled=Boolean(id);$('locate').disabled=true;
    if(!id){returnLive();return}
    draw({historical:true,loading:true,now:Date.now()/1000,stage:null,arms:{},objects:{},targets:[],notes:{}});
    note.textContent='正在读取阶段记录…';
    try{
      const response=await fetch('/api/history/'+encodeURIComponent(id),{cache:'no-store'});
      if(!response.ok)throw Error('读取失败');
      const data=await response.json();if(token!==generation)return;
      record=data;copyButton.disabled=false;track=prepare(record);pos=0;seek.max=String(track.at(-1).time);
      list.replaceChildren(...track.map((s,i)=>new Option((i+1)+' · '+eventName(s.event),String(i))));
      const notes=[];
      if(!record.journal&&record.stage.task==='grasp_cup')notes.push('旧记录未保存中间候选。');
      if(record.frame_source==='planned')notes.push('机械臂按存档规划轨迹预演。');
      if(record.frame_source==='mixed')notes.push('部分阶段使用实测关节记录，其余阶段按存档规划轨迹预演。');
      if(!record.frame_source)notes.push('本次没有可播放的关节轨迹。');
      note.textContent=notes.join(' ');$('playback').hidden=false;show();
    }catch(e){if(token===generation)note.textContent='无法读取这次阶段记录。'+e.message}
  };
  async function catalog(){
    try{const res=await fetch('/api/history',{cache:'no-store'});if(!res.ok)throw Error();
      const items=await res.json(),chosen=select.value;
      stagesById = new Map(items.map(stage => [stage.operation, stage]));
      if(!chosen)note.textContent='';
      const options=items.map(r=>new Option([new Date(r.started*1000).toLocaleString('zh-CN',{hour12:false}),
        r.name,({left:'左臂',right:'右臂'}[r.arm]),outcomes[r.outcome]||r.outcome,r.operation.slice(-6)].filter(Boolean).join(' · '),r.operation));
      const previous = [...select.options].slice(1);
      if(previous.length!==options.length || options.some((o,i)=>o.value!==previous[i].value || o.text!==previous[i].text)){
        const old=select.selectedOptions[0];select.replaceChildren(new Option('实时观测',''),...options);
        if(chosen&&!items.some(r=>r.operation===chosen)&&old)select.add(old);select.value=chosen;
      }
    }catch(e){if(!selected())note.textContent='阶段目录暂时无法读取。'}
    finally{setTimeout(catalog,5000)}
  }
  catalog();return selected;
}

