import {confirmedDiceValue} from '/player.js';

const byId = id => document.getElementById(id);
const sources = {console: '终端输出', events: '阶段事件', activity: '阶段状态'};
const reveal = 'reveal_and_read_dice';

export function stageControls(post) {
  const arm = byId('commandArm'), debug = byId('commandDebug'), height = byId('commandHeight');
  const tilt = byId('commandTilt'), lateral = byId('commandLateral');
  const history = byId('runSelect'), stop = byId('interruptRun'), note = byId('commandNote');
  const output = byId('consoleOutput'), notice = byId('consoleNotice'), copy = byId('copyConsole');
  const buttons = [...document.querySelectorAll('button[data-task]')];
  let state = null, online = false, pending = false, web = null, attempt = null, stopping = '';
  let log = null, timer, evaluation;

  function showButtons() {
    const viewing = Boolean(history.value || state?.historical);
    const blocked = viewing || !online || pending;
    for (const button of buttons) {
      button.disabled = Boolean(blocked || !arm.value || (button.dataset.task === reveal &&
        ![height, tilt, lateral].every(input => Number.isFinite(input.valueAsNumber))));
    }
    stop.disabled = viewing || !online || pending || !web?.running || stopping === web.operation;
    byId('commandStatus').textContent = viewing ? '历史回放' : !online ? '等待连接' :
      pending ? '正在提交' : web?.running ? '运行中 · ' + web.name :
      state?.stage?.active ? '运行中 · ' + state.stage.name : state?.locating ? '正在定位' :
      !arm.value ? '请选择手臂' : '可启动';
    evaluation?.update({state, web, online, pending, viewing, blocked, stopping, manualArm: arm.value});
  }

  function showNotice(message) {
    note.textContent = message;
    evaluation?.notice(message);
  }

  function followLog() {
    const stage = state?.stage;
    const useWeb = web && (web.running || !stage || web.started >= stage.started);
    const id = history.value || (useWeb ? web.operation : stage?.operation) || '';
    if (log?.id === id) return;
    clearTimeout(timer);
    log = {id, offset: 0, source: '', decoder: new TextDecoder()};
    output.value = notice.textContent = '';
    byId('consoleRun').textContent = id;
    copy.disabled = true;
    if (id) readLog(log);
  }

  async function readLog(current) {
    const stage = state?.stage;
    const ended = Boolean(history.value || (stage?.operation === current.id && !stage.active));
    try {
      const res = await fetch('/api/stage-log/' + encodeURIComponent(current.id) + '?offset=' + current.offset,
        {cache: 'no-store', signal: AbortSignal.timeout(8000)});
      if (log !== current) return;
      if (res.status === 404) {
        byId('consoleRun').textContent = current.id + ' · 暂无已记录日志';
        current.done = Boolean(history.value);
        return;
      }
      if (!res.ok) throw Error();
      const bytes = await res.arrayBuffer();
      if (log !== current) return;
      const source = res.headers.get('X-Log-Source'), start = Number(res.headers.get('X-Log-Start'));
      const code = res.headers.get('X-Log-Exit');
      byId('consoleRun').textContent = [current.id, sources[source], code !== null ? '退出码 ' + code : '']
        .filter(Boolean).join(' · ');
      const changed = current.source !== source || start !== current.offset;
      if (current.source && current.source !== source && start > 0) {
        current.offset = 0;
        current.next = 0;
        return;
      }
      if (changed) current.decoder = new TextDecoder();
      const chunk = current.decoder.decode(bytes, {stream: source !== 'activity'});
      const replace = changed || source === 'activity';
      if (replace ? output.value !== chunk : chunk.length > 0) {
        const atEnd = output.scrollTop + output.clientHeight + 2 >= output.scrollHeight;
        if (replace) output.value = chunk;
        else output.setRangeText(chunk, output.value.length, output.value.length, 'preserve');
        if (atEnd) output.scrollTop = output.scrollHeight;
      }
      current.source = source;
      current.offset = start + bytes.byteLength;
      copy.disabled = !output.value;
      current.next = res.headers.get('X-Log-More') === '1' ? 0 : 800;
      current.done = current.next !== 0 && (code !== null || (source !== 'console' && ended) || Boolean(history.value));
    } catch {
      if (log === current) byId('consoleRun').textContent = current.id + ' · 日志读取中断，正在重连';
    } finally {
      if (log === current && !current.done) {
        timer = setTimeout(() => readLog(current), current.next ?? 800);
        delete current.next;
      }
    }
  }

  async function start(button) {
    if (button.disabled || pending) return;
    const args = {task: button.dataset.task, arm: arm.value, debug: debug.checked};
    if (args.task === reveal) {
      args.height_m = height.valueAsNumber / 1000;
      args.tilt_deg = tilt.valueAsNumber;
      args.lateral_m = lateral.valueAsNumber / 1000;
    }
    await launch('/api/stage-start', args);
  }

  async function launch(path, args) {
    if (pending || !online || history.value || state?.historical) return;
    const key = JSON.stringify([path, args]);
    if (attempt?.key !== key) {
      const random = crypto.getRandomValues(new Uint8Array(16));
      attempt = {key, token: Array.from(random, n => n.toString(16).padStart(2, '0')).join('')};
    }
    pending = true;
    showNotice('');
    showButtons();
    try {
      const result = await post(path, {...args, token: attempt.token});
      if (!web || result.started >= web.started) web = result;
      attempt = null;
      showNotice(result.operation);
      followLog();
    } catch (error) {
      if (error.status) attempt = null;
      showNotice(error.status ? error.message : '启动响应中断。可查看运行状态，或用相同参数重试同一编号。');
    } finally {
      pending = false;
      showButtons();
    }
  }

  for (const button of buttons) button.onclick = () => start(button);
  async function interrupt() {
    if (stop.disabled) return;
    stopping = web.operation;
    showButtons();
    try {
      await post('/api/stage-interrupt', {operation: stopping});
      showNotice('已请求中断，正在等待任务退出。');
    } catch (error) {
      stopping = '';
      showNotice(error.message);
    }
    showButtons();
  }
  stop.onclick = interrupt;
  arm.onchange = height.oninput = tilt.oninput = lateral.oninput = showButtons;
  history.addEventListener('change', () => { showButtons(); followLog(); });
  copy.onclick = async () => {
    const selected = log, value = output.value;
    if (!value) return;
    let message;
    try {
      await navigator.clipboard.writeText(value);
      message = '已复制日志';
    } catch {
      if (log !== selected) return;
      output.focus();
      output.select();
      let copied = false;
      try { copied = document.execCommand('copy'); } catch {}
      message = copied ? '已复制日志' : '已选中日志，请手动复制';
    }
    if (log === selected) notice.textContent = message;
  };
  evaluation = evaluationControls({
    start: (command, selectedArm, options) => launch('/api/case-start', {
      task: command.task ?? 'case' + command.caseNumber, arm: selectedArm, ...options
    }),
    reset: selectedArm => launch('/api/stage-start', {
      task: 'release_and_home', arm: selectedArm, debug: false
    }),
    interrupt
  });
  return {
    update(snapshot) {
      state = snapshot;
      if (!snapshot.historical) {
        online = true;
        const latest = snapshot.web_run;
        if (latest && (!web || latest.started >= web.started ||
            (!pending && latest.running && !latest.active_operations?.includes(web.operation)))) web = latest;
        if (attempt && web?.inputs?.token === attempt.token) attempt = null;
      }
      showButtons();
      followLog();
    },
    offline() { online = false; showButtons(); }
  };
}

// Evaluation scenarios may reuse an existing Case through an explicit task.
const case3Instruction = '只计算白骰点数；累计不超过 7 必须继续，超过 7 停止，将骰盅放回原位并报总分';
export const evaluationCommands = [
  {
    id: 'a1',
    caseNumber: 1,
    title: '基础完成',
    instruction: '用骰盅罩住骰子，再把骰盅提起放回原位',
    scene: '骰盅盅口朝下放在桌面右侧；白色骰子在桌面中央。'
  },
  {
    id: 'a2',
    caseNumber: 2,
    title: '摇骰读数',
    instruction: '摇一次骰子，报出点数',
    scene: '骰盅盅口朝下放在桌面右侧；白色骰子在桌面中央。'
  },
  {
    id: 'a3',
    caseNumber: 3,
    title: '点数挑战',
    instruction: case3Instruction,
    scene: '骰盅盅口朝下放在桌面右侧；白色骰子在桌面中央。'
  },
  {
    id: 'a4',
    caseNumber: 4,
    title: '加难与位置泛化',
    instruction: '先倒扣骰盅，再摇骰累计；累计不超过 7 继续，超过 7 停投，保持开盅姿态并报总分。目标分数记为 15。',
    scene: '骰盅盅口朝上放在桌面右前方，白色骰子位于左前方。暂不处理纸盒。'
  },
  {
    id: 'a5',
    caseNumber: 5,
    title: '人为干扰',
    instruction: '累计不超过 7 必须继续；超过 7 立即结束，保持当前持盅姿态并报总分',
    scene: '骰盅盅口朝下放在桌面左侧；白色骰子在桌面中间靠左后。先读点并决定是否继续；继续时侧放骰盅并复位，等待 5 秒，再连续检测骰盅位置。最近三次位置两两偏移均小于 2 cm 后，用最新位置选较近手臂抓盅。停止时保持开盅侧移后的持盅姿态，不再发送动作。'
  },
  {
    id: 'a6',
    caseNumber: 6,
    task: 'case3',
    title: '相似物与背景',
    instruction: case3Instruction,
    scene: '骰盅盅口朝下放在桌面右侧；白色骰子在桌面中央；红色骰子放在白色骰子旁约 60 mm。桌面铺浅木纹桌垫。'
  }
];

export function evaluationControls(actions) {
  const toggle = byId('evaluationMode');
  const panel = byId('evaluationPanel');
  const manual = byId('manualControls');
  const form = byId('evaluationForm');
  const choices = byId('evaluationCommands');
  const instruction = byId('evaluationInstruction');
  const scene = byId('evaluationScene');
  const notice = byId('evaluationNotice');
  const armStatus = byId('evaluationArm');
  const caseArmField = byId('evaluationCaseArmField');
  const caseArm = byId('evaluationCaseArm');
  const case5FastField = byId('evaluationCase5FastField');
  const case5Fast = byId('evaluationCase5Fast');
  const start = byId('evaluationStart');
  const stop = byId('evaluationInterrupt');
  const reset = byId('evaluationReset');
  const resetArm = byId('evaluationResetArm');
  const status = byId('evaluationStatus');
  const result = byId('evaluationResult');
  const dice = byId('evaluationDice');
  const total = byId('evaluationTotal');
  const nextAction = byId('evaluationNextAction');
  const available = new Set([1, 2, 3, 4, 5, 6]);
  const outcomes = {succeeded: '已完成', failed: '失败', rejected: '已拒绝',
    unknown: '结果待核对', ended: '已退出'};
  let selected = evaluationCommands[0];
  let current = {online: false, blocked: true};
  let resetOperation = '';

  function render() {
    const {state, web, online, pending, viewing, blocked, stopping, manualArm} = current;
    caseArmField.hidden = selected.caseNumber !== 4;
    caseArm.disabled = Boolean(blocked);
    case5FastField.hidden = selected.caseNumber !== 5;
    case5Fast.disabled = Boolean(blocked);
    start.disabled = Boolean(blocked || !available.has(selected.caseNumber));
    stop.disabled = Boolean(viewing || !online || pending || !web?.running || stopping === web.operation);
    status.textContent = viewing ? '历史回放' : !online ? '等待连接' :
      pending ? '正在提交' : web?.running ? '运行中 · ' + web.name :
      state?.stage?.active ? '运行中 · ' + state.stage.name : state?.locating ? '正在定位' :
      '可启动';
    start.textContent = pending ? '正在提交…' : '开始';
    const stage = state?.stage;
    if (!viewing && stage?.operation !== resetOperation && ['left', 'right'].includes(stage?.arm)) {
      resetArm.value = stage.arm;
      resetOperation = stage.operation;
    } else if (!resetArm.value && manualArm) {
      resetArm.value = manualArm;
    }
    reset.disabled = Boolean(blocked || !resetArm.value);
    resetArm.disabled = Boolean(blocked);
    const useStage = viewing || !web || stage?.operation === web.operation || stage?.started >= web.started;
    const isCase = useStage && /^case[1-6]$/.test(stage?.task || '');
    const webCase = !viewing && web?.running && /^case[1-6]$/.test(web.task);
    const task = isCase ? stage.task : webCase ? web.task : (selected.task ?? 'case' + selected.caseNumber);
    const selectedArm = isCase ? stage.arm : webCase ? web.arm : null;
    armStatus.textContent = task === 'case4' ?
      (selectedArm === 'left' ? '本次左臂' : selectedArm === 'right' ? '本次右臂' :
        webCase && web.arm === 'auto' ? '正在根据骰盅位置选择手臂' :
          '启动将使用' + (caseArm.value === 'left' ? '左臂' : '右臂')) :
      selectedArm === 'left' ? '自动选臂 · 本次左臂' :
      selectedArm === 'right' ? '自动选臂 · 本次右臂' :
      webCase ? '正在根据骰盅位置选择手臂' : '根据骰盅位置自动选择手臂';
    const value = isCase ? confirmedDiceValue(stage) : null;
    const sum = isCase ? (stage.result?.final_total ?? stage.cumulative_total ??
      (task === 'case2' ? value : null)) : null;
    dice.textContent = task === 'case1' ? '不读点' : Number.isInteger(value) ? String(value) : '待本轮读点';
    total.textContent = task === 'case1' ? '不计分' : String(sum ?? 0);
    if (isCase) {
      if (stage.outcome || (!viewing && !stage.active)) {
        nextAction.textContent = '无后续动作 · ' + (outcomes[stage.outcome] || stage.outcome || '已退出');
      } else {
        nextAction.textContent = stage.next_action ??
          (stage.current_action === '空手回零' ? '无后续动作' : viewing ? '未记录' : '等待流程更新');
      }
    } else {
      nextAction.textContent = webCase ? '正在准备任务' : '等待启动';
    }
    if (!viewing && !online && state) nextAction.textContent = '连接中断，等待更新';
    result.hidden = !isCase;
    if (isCase) {
      const data = stage.result || {};
      const parts = [stage.name, stage.active ? '运行中' : (outcomes[stage.outcome] || stage.outcome)];
      if (data.roll_values?.length) parts.push('各轮点数 ' + data.roll_values.join('、'));
      else if (stage.roll_number) parts.push('第 ' + stage.roll_number + ' 轮');
      if (stage.decision_reason) parts.push(stage.decision_reason);
      if (stage.error) parts.push(stage.error.message);
      result.textContent = parts.filter(Boolean).join(' · ');
    } else if (!viewing && web && /^case[1-6]$/.test(web.task) && !web.running &&
               (web.launch_error || (web.returncode != null && web.returncode !== 0))) {
      result.hidden = false;
      result.textContent = web.name + ' · ' + (web.launch_error || '已退出，退出码 ' + web.returncode + '；详情见运行日志');
    }
  }

  function showSelection(command) {
    selected = command;
    instruction.textContent = command.instruction;
    scene.textContent = command.caseNumber === 5 && case5Fast.checked ?
      '骰盅盅口朝下放在桌面左侧；白色骰子在桌面中间靠左后。第一次摇骰读点后侧放骰盅并复位，等待 5 秒，再检测骰盅稳定并重新抓取。第二轮起掀盖读点，继续时直接盖回并摇骰。累计超过 7 时保持开盅姿态结束。' : command.scene;
    notice.textContent = '';
    render();
  }

  for (const command of evaluationCommands) {
    const enabled = available.has(command.caseNumber);
    const label = document.createElement('label');
    label.className = 'evaluationChoice' + (enabled ? '' : ' unavailable');
    const input = document.createElement('input');
    input.type = 'radio';
    input.name = 'evaluationCommand';
    input.value = command.id;
    input.checked = command === selected;
    input.disabled = !enabled;
    const text = document.createElement('span');
    const number = document.createElement('small');
    number.textContent = 'Case ' + command.caseNumber + (enabled ? '' : ' · 暂未接入');
    const title = document.createElement('strong');
    title.textContent = command.title;
    text.append(number, title);
    label.append(input, text);
    choices.append(label);
    input.addEventListener('change', () => {
      if (input.checked) showSelection(command);
    });
  }

  toggle.addEventListener('click', () => {
    const entering = panel.hidden;
    panel.hidden = !entering;
    manual.hidden = entering;
    toggle.setAttribute('aria-pressed', String(entering));
    toggle.textContent = entering ? '退出评测模式' : '评测模式';
    if (entering) choices.querySelector('input:checked').focus();
  });
  stop.addEventListener('click', actions.interrupt);
  caseArm.addEventListener('change', render);
  case5Fast.addEventListener('change', () => showSelection(selected));
  resetArm.addEventListener('change', render);
  reset.addEventListener('click', () => {
    if (!reset.disabled) actions.reset(resetArm.value);
  });
  form.addEventListener('submit', event => {
    event.preventDefault();
    if (!start.disabled) {
      const options = selected.caseNumber === 5 ? {fast_mode: case5Fast.checked} : {};
      actions.start(selected, selected.caseNumber === 4 ? caseArm.value : 'auto', options);
    }
  });
  showSelection(selected);
  return {
    update(value) { current = value; render(); },
    notice(message) { notice.textContent = message; }
  };
}
