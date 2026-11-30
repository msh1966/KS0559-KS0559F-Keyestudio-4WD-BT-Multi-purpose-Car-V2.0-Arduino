(() => {
  'use strict';

  const picker = get('data-source');
  const modeSelect = get('live-mode');
  const startButton = get('live-start');
  const stopButton = get('live-stop');
  const status = get('live-status');
  const keys = { ArrowUp: 'up', ArrowDown: 'down', ArrowLeft: 'left', ArrowRight: 'right' };
  const stopReasons = {
    1: 'Зупинка оператором', 2: 'Зупинка: втрачено зв’язок із комп’ютером',
    3: 'Зупинка: сканування не підтвердило достатнього просвіту',
    4: 'Зупинка: перешкода попереду ближче 18 см', 5: 'Завершено автоматичний заїзд',
    6: 'Зупинка: немає відлуння під час руху вперед',
  };
  const owner = crypto.randomUUID();
  let calibration = [20, 90, 90, 20];
  let liveState = { ready: false, running: false, leased: false };
  let ownsControl = false;
  let held = '';
  let posted = 0;
  let commandInFlight = false;
  let controlEpoch = 0;
  let ownsSince = 0;
  let message = '';
  let instance = '';
  let lastId = 0;
  let scanCycle = null;
  let runMode = null;
  let frame = emptyFrame();
  let demo;

  function emptyFrame() {
    const pose = { x: 38, y: 90, heading: 0 };
    return {
      phase: 'Очікування початку заїзду', pose, trace: [pose], scan: [], current: null,
      grid: new Int8Array(columns * rows), commands: [], drive: null,
    };
  }

  function log(command) {
    frame.commands = [command, ...frame.commands].slice(0, 4);
  }

  function applyEvent(event) {
    if (event.kind === 'begin') {
      frame = emptyFrame();
      scanCycle = null;
      runMode = event.mode === 1 ? 'manual' : 'auto';
      frame.phase = runMode === 'auto' ? 'Авто · сканування на місці' : 'Ручний · очікування клавіші';
      return;
    }
    if (event.kind === 'end') {
      frame.drive = null;
      frame.current = null;
      if (runMode !== null) {
        const label = stopReasons[event.reason];
        frame.phase = label;
        log({ cycle: scanCycle, scan: [...frame.scan], kind: 'stop', label,
              reason: 'На обидва борти подано команду зупинки.', left: 'stop', right: 'stop' });
      }
      runMode = null;
      return;
    }
    if (runMode === null) return;
    if (event.kind === 'echo') {
      if (event.cycle !== scanCycle) {
        scanCycle = event.cycle;
        frame.scan = [];
      }
      const sample = { angle: event.angle, echoUs: event.echoUs || null,
                       distance: event.echoUs ? Math.floor(event.echoUs / 58) : null };
      frame.scan = [...frame.scan.filter(item => item.angle !== sample.angle), sample];
      frame.current = sample;
      updateMap(frame.grid, frame.pose, sample);
      frame.phase = runMode === 'auto' ? `Цикл ${event.cycle} · вимір ${frame.scan.length} із 5` : 'Ручний · вимір прямо';
      return;
    }
    if (event.kind === 'drive') {
      const code = event.motion;
      const turning = Math.abs(code) > 1;
      const label = code === 1 ? 'Рух уперед' : code === -1 ? 'Рух назад' : `Поворот ${code < 0 ? 'ліворуч' : 'праворуч'}`;
      const input = frame.scan.map(sample => `${90 - sample.angle}° · ${distanceLabel(sample.distance)}`).join(', ');
      const evaluated = runMode === 'auto' && frame.scan.length === angles.length ? chooseMovement(frame.scan) : null;
      const explained = evaluated && (code === 1 ? evaluated.kind === 'advance' : code === evaluated.degrees);
      const reason = runMode === 'manual' ? 'Команда зі стрілки клавіатури.'
        : explained ? evaluated.reason : `Arduino видала команду. Отримані виміри: ${input || '—'}.`;
      const drive = {
        cycle: event.cycle, scan: [...frame.scan], kind: turning ? 'turn' : 'advance',
        label: runMode === 'auto' && turning ? `${label} на ${Math.abs(code)}°` : label,
        reason, duration: event.duration / 1000, effort: event.effort, motion: code,
        left: code < 0 ? 'back' : 'forward', right: code === -1 || code > 1 ? 'back' : 'forward',
      };
      frame.current = null;
      frame.phase = drive.label;
      frame.drive = drive;
      log(drive);
      return;
    }
    if (event.kind === 'moved') {
      const seconds = event.duration / 1000;
      const kind = event.motion;
      if (Math.abs(kind) === 1) {
        const speed = kind > 0 ? calibration[0] : calibration[3];
        frame.pose = { ...frame.pose, ...project(frame.pose, frame.pose.heading, kind * speed * seconds) };
        frame.trace.push(frame.pose);
      } else {
        const turnRate = kind < 0 ? calibration[1] : calibration[2];
        frame.pose = { ...frame.pose, heading: (frame.pose.heading + Math.sign(kind) * turnRate * seconds) % 360 };
      }
      if (frame.drive && frame.drive.motion === kind) frame.drive.duration = seconds;
      frame.drive = null;
      frame.phase = frame.pose.x < 0 || frame.pose.x > widthCm || frame.pose.y < 0 || frame.pose.y > heightCm
        ? 'Оцінка положення за межами карти' : 'Привід зупинено · положення оновлено';
    }
  }

  function inLiveMode() { return picker.value === 'live'; }

  function display() {
    const active = liveState.running || liveState.leased || commandInFlight;
    status.textContent = message || liveState.message || 'Пошук Bluetooth-модуля…';
    startButton.disabled = !liveState.ready || active || ownsControl;
    stopButton.disabled = !liveState.ready || !(active || ownsControl);
    modeSelect.disabled = active || ownsControl;
    get('key-help').hidden = modeSelect.value !== 'manual';
    if (inLiveMode()) {
      frames = [frame];
      index = 0;
      render();
      if (!liveState.ready && frame.drive) get('drive-status').textContent = 'Очікується зупинка після втрати зв’язку';
    }
  }

  async function send(action, details = {}) {
    const sequence = ++posted;
    const reply = await fetch('/command', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ action, owner, sequence, ...details }), signal: AbortSignal.timeout(2500),
    });
    const data = await reply.json();
    if (!reply.ok) throw Error(data.error);
  }

  async function stop() {
    controlEpoch += 1;
    held = '';
    ownsControl = false;
    message = '';
    try { await send('stop'); }
    catch (error) { message = error.message; }
    display();
  }

  function sendHold() {
    if (!ownsControl || !inLiveMode()) return;
    const epoch = controlEpoch;
    send('hold', { direction: keys[held] || 'stop' }).catch(error => {
      if (!ownsControl || epoch !== controlEpoch) return;
      message = error.message;
      held = '';
      ownsControl = false;
      display();
    });
  }

  async function poll() {
    const requestedAt = performance.now();
    try {
      const response = await fetch(`/state?after=${lastId}`, { cache: 'no-store', signal: AbortSignal.timeout(1700) });
      if (!response.ok) throw Error('Помилка читання телеметрії.');
      const update = await response.json();
      if (update.instance !== instance) {
        instance = update.instance;
        if (lastId) {
          lastId = 0;
          frame = emptyFrame();
          runMode = null;
          ownsControl = false;
          held = '';
          return;
        }
      }
      calibration = update.calibration;
      liveState = update;
      for (const event of update.events) {
        applyEvent(event);
        lastId = event.id;
      }
      if (!liveState.leased && !commandInFlight && requestedAt >= ownsSince) {
        ownsControl = false;
        held = '';
      }
    } catch (error) {
      liveState = { ready: false, running: false, leased: false, message: 'Очікування локального моста Bluetooth…' };
      ownsControl = false;
      held = '';
    } finally {
      display();
      window.setTimeout(poll, 190);
    }
  }

  function switchSource() {
    pause();
    const live = inLiveMode();
    if (live) {
      demo = { frames, index, outline: get('outline').checked };
      get('outline').checked = false;
    } else {
      if (ownsControl || commandInFlight) void stop();
      ({ frames, index } = demo);
      get('outline').checked = demo.outline;
    }
    for (const id of ['arena-picker', 'outline-picker', 'demo-controls', 'demo-note']) get(id).hidden = live;
    for (const id of ['live-controls', 'live-note']) get(id).hidden = !live;
    get('source-badge').textContent = live ? 'Bluetooth LE' : 'Симуляція';
    if (live) display(); else render();
  }

  function newKey(event) {
    if (!Object.hasOwn(keys, event.key) || modeSelect.value !== 'manual' || !inLiveMode() || !ownsControl) return;
    if (event.target.matches?.('input, select, textarea, [contenteditable]')) return;
    event.preventDefault();
    if (event.repeat) return;
    held = event.key;
    sendHold();
  }

  function releaseKey(event) {
    if (event.key !== held) return;
    event.preventDefault();
    held = '';
    sendHold();
  }

  startButton.addEventListener('click', async () => {
    const mode = modeSelect.value;
    const epoch = ++controlEpoch;
    message = '';
    commandInFlight = true;
    display();
    try {
      await send('start', { mode });
      if (epoch === controlEpoch && inLiveMode() && !document.hidden) {
        ownsControl = true;
        ownsSince = performance.now();
        startButton.blur();
        sendHold();
      } else if (epoch === controlEpoch) await stop();
    } catch (error) { message = error.message; }
    finally { commandInFlight = false; display(); }
  });
  stopButton.addEventListener('click', stop);
  modeSelect.addEventListener('change', display);
  picker.addEventListener('change', switchSource);
  window.addEventListener('keydown', newKey);
  window.addEventListener('keyup', releaseKey);
  window.addEventListener('blur', () => {
    if (!held) return;
    held = '';
    sendHold();
  });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && ownsControl) void stop();
  });
  window.addEventListener('pagehide', () => {
    if (!ownsControl && !commandInFlight) return;
    const command = JSON.stringify({ action: 'stop', owner, sequence: ++posted });
    navigator.sendBeacon('/command', new Blob([command], { type: 'application/json' }));
  });
  window.setInterval(sendHold, 160);
  get('source-picker').hidden = false;
  switchSource();
  void poll();
})();
