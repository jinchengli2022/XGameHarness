const byId = id => document.getElementById(id);
const sources = {console: '终端输出', events: '阶段事件', activity: '阶段状态'};
const reveal = 'reveal_and_read_dice';

export function stageControls(post) {
  const arm = byId('commandArm'), debug = byId('commandDebug'), height = byId('commandHeight');
  const history = byId('runSelect'), stop = byId('interruptRun'), note = byId('commandNote');
  const output = byId('consoleOutput'), notice = byId('consoleNotice'), copy = byId('copyConsole');
  const buttons = [...document.querySelectorAll('button[data-task]')];
  let state = null, online = false, pending = false, web = null, attempt = null, stopping = '';
  let log = null, timer;

  function showButtons() {
    const viewing = Boolean(history.value || state?.historical);
    const blocked = viewing || !online || pending || web?.running || state?.stage?.active || state?.locating;
    for (const button of buttons) {
      button.disabled = Boolean(blocked || !arm.value || (button.dataset.task === reveal &&
        !(Number.isFinite(height.valueAsNumber) && height.valueAsNumber > 0)));
    }
    stop.disabled = viewing || !online || pending || !web?.running || stopping === web.operation;
    byId('commandStatus').textContent = viewing ? '历史回放' : !online ? '等待连接' :
      pending ? '正在提交' : web?.running ? '运行中 · ' + web.name :
      state?.stage?.active ? '运行中 · ' + state.stage.name : state?.locating ? '正在定位' :
      !arm.value ? '请选择手臂' : '可启动';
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
    if (args.task === reveal) args.height_m = height.valueAsNumber / 1000;
    const key = JSON.stringify(args);
    if (attempt?.key !== key) {
      const random = crypto.getRandomValues(new Uint8Array(16));
      attempt = {key, token: Array.from(random, n => n.toString(16).padStart(2, '0')).join('')};
    }
    pending = true;
    note.textContent = '';
    showButtons();
    try {
      const result = await post('/api/stage-start', {...args, token: attempt.token});
      if (!web || result.started >= web.started) web = result;
      attempt = null;
      note.textContent = result.operation;
      followLog();
    } catch (error) {
      if (error.status) attempt = null;
      note.textContent = error.status ? error.message : '启动响应中断。可查看运行状态，或用相同参数重试同一编号。';
    } finally {
      pending = false;
      showButtons();
    }
  }

  for (const button of buttons) button.onclick = () => start(button);
  stop.onclick = async () => {
    if (stop.disabled) return;
    stopping = web.operation;
    showButtons();
    try {
      await post('/api/stage-interrupt', {operation: stopping});
      note.textContent = '已请求中断，正在等待阶段退出。';
    } catch (error) {
      stopping = '';
      note.textContent = error.message;
    }
    showButtons();
  };
  arm.onchange = height.oninput = showButtons;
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
  return {
    update(snapshot) {
      state = snapshot;
      if (!snapshot.historical) {
        online = true;
        const latest = snapshot.web_run;
        if (latest && (!web || latest.started >= web.started)) web = latest;
        if (attempt && web?.inputs?.token === attempt.token) attempt = null;
      }
      showButtons();
      followLog();
    },
    offline() { online = false; showButtons(); }
  };
}
