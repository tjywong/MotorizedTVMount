const ui = new WebUI();
const $ = (sel, root = document) => root.querySelector(sel);

const log = $('#log');
const history = [];
let historyPos = 0;
const motorCards = {};
const steps = {};          // last known position of each motor, from status
let busy = false;
let tracking = false;      // tracking mode: manual controls are locked

// ---- Jogging and turning. A tap moves one step; holding (a button or an arrow key)
// sends the next step each time the last one finishes, so it keeps going until you
// let go. It stops by itself if a step didn't move anything (a limit, or drivers off).
let hold = null;           // {next: sends one step, read: position now, from, btn, key}
let waiting = false;       // a step was sent and we haven't seen the move finish yet
let waitingSince = 0;

function stepHold(h) {
  h.from = h.read();
  h.next();
  waiting = true;
  waitingSince = Date.now();
}

function startHold(h) {
  if (waiting && Date.now() - waitingSince > 4000) waiting = false;   // a reply got lost
  if (busy || waiting) return false;
  hold = h;
  h.btn?.classList.add('held');
  stepHold(h);
  return true;
}

function releaseHold() {
  if (hold) hold.btn?.classList.remove('held');
  hold = null;
}

function jogHold(motor, dir, root, btn) {
  return {
    btn,
    read: () => steps[motor === 'both' ? 'a' : motor],
    next: () => send(`mm ${motor} ${dir * (parseFloat($('.jog-step', root).value) || 1)}`),
  };
}

function attachHold(btn, makeHold) {
  btn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    if (startHold(makeHold())) btn.setPointerCapture?.(e.pointerId);
  });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => btn.addEventListener(ev, releaseHold));
  btn.addEventListener('contextmenu', (e) => e.preventDefault());
}

function attachJog(root, motor) {
  root.querySelectorAll('.jog-btn').forEach((btn) =>
    attachHold(btn, () => jogHold(motor, parseInt(btn.dataset.dir, 10), root, btn)));
}

function print(text) {
  log.textContent += text + '\n';
  const lines = log.textContent.split('\n');
  if (lines.length > 400) log.textContent = lines.slice(-400).join('\n');
  log.scrollTop = log.scrollHeight;
}

function send(line) {
  line = line.trim();
  if (!line) return;
  ui.send_message('command', { line });
}

ui.on_connect(() => {
  $('#conn').textContent = 'connected';
  $('#conn').className = 'pill on';
});
ui.on_disconnect(() => {
  $('#conn').textContent = 'disconnected';
  $('#conn').className = 'pill off';
});

ui.on_message('output', (data) => print(data.text));

ui.on_message('status', (data) => {
  busy = data.busy;
  $('#busy').textContent = data.busy ? 'moving' : 'idle';
  $('#busy').className = 'pill ' + (data.busy ? 'moving' : 'idle');
  $('#estop-banner').hidden = !data.estop;
  $('#stall-banner').hidden = !data.stall;
  if (data.stall) {
    const which = data.stall_which || [];
    $('#stall-which').textContent = which.length ? 'Lift ' + which.join(' and ') : 'A lift';
  }
  if (data.tracking) drawTracking(data.tracking, data);
  for (const m of data.motors) {
    let card = motorCards[m.name];
    if (!card) card = motorCards[m.name] = makeMotorCard(m.name, data.range);
    steps[m.name] = m.steps;
    $('.steps', card).textContent = m.steps;
    $('.nut', card).textContent = m.nut_mm.toFixed(2) + ' mm';
    $('.ext', card).textContent = m.ext_mm.toFixed(1) + ' mm';
    $('.limit', card).textContent = m.limit;
    const en = $('.en', card);
    en.textContent = m.enabled ? 'on' : 'off';
    en.className = 'pill en ' + (m.enabled ? 'on' : 'off');
    drawTravel(card, m);
    drawCalibration(card, m);
    const free = $('.free-jog', card);
    free.checked = !m.soft;
    free.parentElement.classList.toggle('on', !m.soft);
    $('.reverse', card).checked = !!m.inverted;
  }
  if (data.tilt) drawTilt(data.tilt);
  drawSpeed(data);
  if (!data.busy && waiting) {
    waiting = false;
    if (hold) {
      if (hold.read() === hold.from) releaseHold();   // didn't move: at a limit, or drivers off
      else stepHold(hold);
    }
  }
});

// ---- TV angle. The board's angle is + when lift b is further out; on the page + means
// the screen turns left as seen from in front, which is the same unless lift a is on the right.
let lastTilt = null;
const swapBox = $('#tv-swap');
try { swapBox.checked = localStorage.getItem('tv-swap') === '1'; } catch (e) { /* no storage */ }
const side = () => (swapBox.checked ? -1 : 1);         // page angle = board angle * side()

function turnHold(turn, btn, key) {
  return {
    btn, key,
    read: () => `${steps.a},${steps.b}`,
    next: () => send(`tiltby ${turn * side() * (parseFloat($('#tv-step').value) || 1)}`),
  };
}

function fmtAngle(a) {
  if (Math.abs(a) < 0.05) return '0.0° level';
  return `${Math.abs(a).toFixed(1)}° ${a > 0 ? 'left' : 'right'}`;
}

// Turning speed in °/s on the page's left/right convention; "still" when not turning
function fmtSwivel(rate) {
  const r = (rate || 0) * side();
  if (Math.abs(r) < 0.05) return 'still';
  return `${Math.abs(r).toFixed(1)}°/s ${r > 0 ? 'left' : 'right'}`;
}

function drawTilt(t) {
  lastTilt = t;
  const s = side();
  $('#tv-angle').textContent = fmtAngle(t.angle * s);
  const sw = fmtSwivel(t.rate);
  $('#tv-swivel').textContent = sw === 'still' ? '' : `turning ${sw}`;
  $('#tv-margin').textContent = t.margin;
  const trim = t.trim || [0, 0];
  const zeroed = trim.some((v) => Math.abs(v) >= 0.05);
  const mm = (v) => (v >= 0 ? '+' : '') + v.toFixed(1) + ' mm';
  $('#tv-reset-zero').hidden = !zeroed;
  $('#tv-zero-note').textContent = zeroed
    ? `(it adjusted the lifts' distances: a ${mm(trim[0])}, b ${mm(trim[1])})` : '';
  const err = $('#tv-error');
  err.hidden = !t.error;
  err.textContent = t.error || '';
  const pill = $('#tv-compact');
  const fast = t.mode === 'fast';
  document.querySelectorAll('input[name="tv-mode"]').forEach((r) => { r.checked = r.value === t.mode; });
  $('#tv-mode-hint').textContent = fast
    ? 'Fastest turning: both lifts move on every turn, one out and one in, so it turns about twice as fast; the TV sits further from the wall.'
    : 'Most compact: every turn puts both lifts as far back as they can go for that angle; only one lift moves at a time.';
  if (t.error) {
    $('#tv-range').textContent = '';
    pill.textContent = '';
  } else {
    const [lo, hi] = [t.min * s, t.max * s].sort((x, y) => x - y);
    $('#tv-range').textContent = `reaches ${fmtAngle(lo)} to ${fmtAngle(hi)}`;
    if (t.in_pose !== undefined) {           // not sent mid-move
      const name = fast ? 'fast pose' : 'most compact';
      pill.textContent = t.in_pose ? name : `not in ${name}`;
      pill.className = 'pill ' + (t.in_pose ? 'yes' : 'no');
    }
  }
  drawTopView(t, s);
}

// Top view, true to scale: wall at the top, lifts pushing the TV toward you (bottom).
function drawTopView(t, s) {
  const svg = $('#tv-view');
  const reach = Math.max(t.ext[0], t.ext[1], ...(t.win ? t.win.flat() : [])) + (t.margin || 0);
  const k = Math.min(200 / t.spacing, 118 / Math.max(reach, 1));
  const wallY = 16, half = (t.spacing * k) / 2;
  // left-hand lift is a unless a is on the right
  const lifts = [{ name: 'a', i: 0 }, { name: 'b', i: 1 }];
  if (s < 0) lifts.reverse();
  lifts[0].x = 150 - half;
  lifts[1].x = 150 + half;
  let out = `<line class="wall" x1="10" y1="${wallY}" x2="290" y2="${wallY}"/>`;
  for (const l of lifts) {
    l.y = wallY + t.ext[l.i] * k;
    if (t.win) {
      const [lo, hi] = t.win[l.i];
      out += `<line class="win" x1="${l.x}" y1="${wallY + lo * k}" x2="${l.x}" y2="${wallY + hi * k}"/>`;
    }
    out += `<line class="lift" x1="${l.x}" y1="${wallY}" x2="${l.x}" y2="${l.y}"/>`;
    out += `<text x="${l.x + 6}" y="${wallY + 14}">${l.name}</text>`;
  }
  // the TV: through both lift ends, a bit wider than the lifts, with a tick showing where it faces
  const [p, q] = lifts, dx = q.x - p.x, dy = q.y - p.y, len = Math.hypot(dx, dy);
  const ux = dx / len, uy = dy / len, over = 0.25 * len;
  const cx = (p.x + q.x) / 2, cy = (p.y + q.y) / 2;
  out += `<line class="screen" x1="${p.x - ux * over}" y1="${p.y - uy * over}" x2="${q.x + ux * over}" y2="${q.y + uy * over}"/>`;
  out += `<line class="face" x1="${cx}" y1="${cy}" x2="${cx - uy * 16}" y2="${cy + ux * 16}"/>`;
  out += `<text x="12" y="11">wall</text>`;
  svg.innerHTML = out;
}

function drawSpeed(data) {
  for (const [id, v] of [['#speed-input', data.speed], ['#accel-input', data.accel]]) {
    const input = $(id);
    if (v !== undefined && document.activeElement !== input) input.value = v;
  }
  if (data.speed_limit) $('#speed-input').max = data.speed_limit;
}
$('#speed-form').addEventListener('submit', (e) => {
  e.preventDefault();
  const v = parseFloat($('#speed-input').value), a = parseFloat($('#accel-input').value);
  if (Number.isFinite(v)) send(`speed ${v}`);
  if (Number.isFinite(a)) send(`accel ${a}`);
  document.activeElement?.blur();
});
document.querySelectorAll('input[name="tv-mode"]').forEach((r) =>
  r.addEventListener('change', () => { if (r.checked) send(`tiltmode ${r.value}`); r.blur(); }));

document.querySelectorAll('#tv-jog .jog-btn').forEach((btn) =>
  attachHold(btn, () => turnHold(parseInt(btn.dataset.turn, 10), btn)));
$('#tv-level').addEventListener('click', () => send('tilt 0'));
$('#tv-set-zero').addEventListener('click', () => {
  if (confirm("Is the TV straight now? This makes it 0° and adjusts both lifts' distances to match " +
              '(both read the same at 0°). Tracking limits and Level are measured from it.')) send('setangle 0');
});
$('#tv-reset-zero').addEventListener('click', () => send('resetangle'));
$('#tv-goto').addEventListener('submit', (e) => {
  e.preventDefault();
  const v = parseFloat($('#tv-input').value);
  if (Number.isFinite(v)) send(`tilt ${v * side()}`);
});
swapBox.addEventListener('change', () => {
  try { localStorage.setItem('tv-swap', swapBox.checked ? '1' : '0'); } catch (e) { /* no storage */ }
  if (lastTilt) drawTilt(lastTilt);
});

// Arrow keys: ← turns left, → turns right; hold to keep turning. Ignored while typing.
document.addEventListener('keydown', (e) => {
  if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
  if (tracking || !$('#tv-keys').checked || e.metaKey || e.ctrlKey || e.altKey) return;
  if (e.target.closest?.('textarea, select, input:not([type="checkbox"]):not([type="radio"])')) return;
  e.preventDefault();
  if (hold && hold.key === e.key) return;              // already turning; key repeat
  const turn = e.key === 'ArrowLeft' ? 1 : -1;
  startHold(turnHold(turn, $(`#tv-jog [data-turn="${turn}"]`), e.key));
});
document.addEventListener('keyup', (e) => { if (hold && hold.key && hold.key === e.key) releaseHold(); });
window.addEventListener('blur', releaseHold);

// Measured points, with the model's value beside each so you can see how far off it is.
const MODES = { model: 'geometry model', offset: 'model + 1 point', measured: 'your measurements' };
function drawCalibration(card, m) {
  $('.cal-mode', card).textContent = '· using ' + MODES[m.cal_mode];
  const problem = $('.cal-problem', card);
  problem.hidden = !m.cal_problem;
  problem.textContent = m.cal_problem || '';
  const key = JSON.stringify(m.cal);
  const body = $('.cal-table tbody', card);
  if (body.dataset.key === key) return;        // unchanged: don't redraw under the user's tap
  body.dataset.key = key;
  $('.cal-table', card).hidden = !m.cal.length;
  body.innerHTML = m.cal.map((p) => {
    const diff = p.model - p.measured;
    return `<tr><td>${p.nut_mm.toFixed(2)} mm</td><td>${p.measured.toFixed(1)} mm</td>` +
      `<td>${p.model.toFixed(1)} mm</td><td>${(diff >= 0 ? '+' : '') + diff.toFixed(1)}</td>` +
      `<td><button class="cal-del" data-steps="${p.steps}" title="Delete this point">✕</button></td></tr>`;
  }).join('');
}

// The travel bar: the shaded part is the allowed range, the marker is the nut. With
// free jog the nut may sit outside the range, so the scale stretches to show it.
function drawTravel(card, m) {
  const lo = Math.min(m.min, m.steps), hi = Math.max(m.max, m.steps), span = Math.max(1, hi - lo);
  const pct = (v) => ((v - lo) / span) * 100 + '%';
  const inside = $('.travel-in', card), pos = $('.travel-pos', card);
  inside.style.left = pct(m.min);
  inside.style.width = ((m.max - m.min) / span) * 100 + '%';
  pos.style.left = pct(m.steps);
  pos.classList.toggle('out', m.steps < m.min || m.steps > m.max);
  $('.lo', card).textContent = 'lower ' + m.min_mm.toFixed(2) + ' mm';
  $('.hi', card).textContent = 'upper ' + m.max_mm.toFixed(2) + ' mm';
}

function makeMotorCard(name, range) {
  const card = $('#motor-tpl').content.firstElementChild.cloneNode(true);
  $('.name', card).textContent = name;
  const input = $('.ext-input', card);
  input.min = range[0];
  input.max = range[1];
  input.placeholder = `${range[0]}–${range[1]} mm`;
  attachJog(card, name);
  const free = $('.free-jog', card);
  free.id = 'free-' + name;
  $('.jog-step', card).id = 'step-' + name;
  free.addEventListener('change', () => send(`limits ${name} ${free.checked ? 'off' : 'on'}`));
  const rev = $('.reverse', card);
  rev.id = 'reverse-' + name;
  rev.addEventListener('change', () => send(`reverse ${name} ${rev.checked ? 'on' : 'off'}`));
  $('.set-min', card).addEventListener('click', () => send(`setmin ${name}`));
  $('.set-max', card).addEventListener('click', () => send(`setmax ${name}`));
  $('.reset-lim', card).addEventListener('click', () => send(`resetlimits ${name}`));
  const calInput = $('.cal-input', card), calNut = $('.cal-nut', card);
  calInput.id = 'cal-' + name;
  calNut.id = 'cal-nut-' + name;
  $('.cal-form', card).addEventListener('submit', (e) => {
    e.preventDefault();
    const v = parseFloat(calInput.value), nut = parseFloat(calNut.value);
    if (!Number.isFinite(v)) {             // say so instead of doing nothing
      calInput.setCustomValidity('Type the extension you measured at this nut position');
      calInput.reportValidity();
      calInput.addEventListener('input', () => calInput.setCustomValidity(''), { once: true });
      return;
    }
    send(Number.isFinite(nut) ? `calpoint ${name} ${nut} ${v}` : `record ${name} ${v}`);
    calInput.value = calNut.value = '';
  });
  const nutInput = $('.nut-input', card);
  nutInput.id = 'nut-' + name;
  $('.nut-form', card).addEventListener('submit', (e) => {
    e.preventDefault();
    const v = parseFloat(nutInput.value);
    if (Number.isFinite(v)) { send(`setnut ${name} ${v}`); nutInput.value = ''; }
  });
  // Tap ✕ once to arm it, again to delete (no confirm() popup: phones can block those).
  $('.cal-table', card).addEventListener('click', (e) => {
    const b = e.target.closest('.cal-del');
    if (!b) return;
    if (!b.classList.contains('armed')) {
      card.querySelectorAll('.cal-del.armed').forEach((x) => { x.classList.remove('armed'); x.textContent = '✕'; });
      b.classList.add('armed');
      b.textContent = 'Delete?';
      return;
    }
    send(`uncal ${name} ${b.dataset.steps}`);
  });
  $('.goto', card).addEventListener('submit', (e) => {
    e.preventDefault();
    if (input.value) send(`ext ${name} ${input.value}`);
  });
  $('#motors').appendChild(card);
  return card;
}

document.querySelectorAll('[data-cmd]').forEach((b) =>
  b.addEventListener('click', () => send(b.dataset.cmd)));
$('#stop').addEventListener('click', () => { releaseHold(); send('stop'); });

// ---- Emergency stop: the button, or Esc anywhere on the page
function emergencyStop() {
  releaseHold();
  ui.send_message('estop', {});
}
$('#estop').addEventListener('click', emergencyStop);
document.addEventListener('keydown', (e) => { if (e.key === 'Escape') emergencyStop(); });
$('#estop-clear').addEventListener('click', () => ui.send_message('reset_estop', {}));
$('#stall-clear').addEventListener('click', () => ui.send_message('reset_stall', {}));

// ---- Control mode and who to follow
document.querySelectorAll('input[name="mode"]').forEach((r) =>
  r.addEventListener('change', () => { if (r.checked) { releaseHold(); ui.send_message('mode', { mode: r.value }); } r.blur(); }));
document.querySelectorAll('input[name="people"]').forEach((r) =>
  r.addEventListener('change', () => { if (r.checked) ui.send_message('people', { mode: r.value }); r.blur(); }));
$('#reverse').addEventListener('change', (e) => ui.send_message('reverse', { on: e.target.checked }));

function drawTracking(t, data) {
  tracking = t.active;
  $('#manual').disabled = t.active;
  if (t.active) releaseHold();
  const pill = $('#mode-pill');
  pill.textContent = t.active ? 'tracking' : 'manual';
  pill.className = 'pill ' + (t.active ? 'on' : 'idle');
  // Show the board's state (a refused switch to Tracking flips back to Manual)
  document.querySelectorAll('input[name="mode"]').forEach((r) => { r.checked = r.value === (t.active ? 'tracking' : 'manual'); });
  document.querySelectorAll('input[name="people"]').forEach((r) => { r.checked = r.value === t.people_mode; });
  drawPick(t);
  $('#reverse').checked = t.reverse;
  $('#t-state').textContent = t.state;
  $('#t-people').textContent = t.people;
  $('#t-rate').textContent = `${t.rate.toFixed(1)}/s · ${t.infer_ms} ms`;
  const tv = data.tilt ? data.tilt.angle * side() : null;
  const aim = t.aim === null ? '–' : `${(t.aim * side()).toFixed(1)}°`;
  $('#t-aim').textContent = `${aim} / ${tv === null ? '–' : tv.toFixed(1) + '°'}`;
  $('#t-swivel').textContent = data.tilt ? fmtSwivel(data.tilt.rate) : '–';
  const msg = $('#t-msg');
  const text = t.camera_error ? `Camera: ${t.camera_error}` : t.message;
  msg.hidden = !text;
  msg.textContent = text ? text.charAt(0).toUpperCase() + text.slice(1) : '';
  $('#t-backend').textContent = `Body detection runs on ${t.backend === 'onnxruntime' ? 'ONNX Runtime' : 'OpenCV DNN'}.`;
  if (data.track_limit) $('#t-limit').textContent = data.track_limit;
  $('#cam-state').textContent = t.camera_error ? 'no camera' : '';
  $('#cam-state').className = 'pill ' + (t.camera_error ? 'off' : '');
}

// ---- Camera view with what the body detection sees
const SKELETON = [[5, 6], [5, 7], [7, 9], [6, 8], [8, 10], [5, 11], [6, 12], [11, 12],
  [11, 13], [13, 15], [12, 14], [14, 16], [0, 1], [0, 2], [1, 3], [2, 4]];
const canvas = $('#view');
const ctx = canvas.getContext('2d');
const viewImg = new Image();
let viewOverlay = null;
const mirrorBox = $('#mirror');
try { mirrorBox.checked = localStorage.getItem('mirror') === '1'; } catch (e) { /* no storage */ }
mirrorBox.addEventListener('change', () => {
  try { localStorage.setItem('mirror', mirrorBox.checked ? '1' : '0'); } catch (e) { /* no storage */ }
});

// Click a person in the picture to follow them (the board finds whose box it was)
canvas.addEventListener('click', (e) => {
  const r = canvas.getBoundingClientRect();
  let x = (e.clientX - r.left) / r.width;
  const y = (e.clientY - r.top) / r.height;
  if (mirrorBox.checked) x = 1 - x;
  ui.send_message('pick', { x, y });
});
$('#pick-clear').addEventListener('click', () => ui.send_message('pick', { clear: true }));
function drawPick(t) {
  $('#pick-clear').hidden = !t.picked;
  $('#pick-state').textContent = t.picked
    ? 'Following the person you picked (green box).' + (t.active ? '' : ' Switch to Tracking to turn the TV.')
    : 'Click a person in the picture to follow them.';
}

ui.on_message('view', (data) => {
  viewOverlay = data.overlay;
  viewImg.src = data.image;
});

viewImg.onload = () => {
  $('#view-msg').hidden = true;
  const w = viewImg.naturalWidth, h = viewImg.naturalHeight;
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  const mirror = mirrorBox.checked;
  ctx.save();
  if (mirror) { ctx.translate(w, 0); ctx.scale(-1, 1); }
  ctx.drawImage(viewImg, 0, 0);
  ctx.restore();
  if (viewOverlay) drawOverlay(viewOverlay, w, h, mirror);
};

function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

function drawOverlay(ov, w, h, mirror) {
  const X = (x) => (mirror ? 1 - x : x) * w, Y = (y) => y * h;
  const col = { target: css('--v-target'), other: css('--v-other'), com: css('--v-com'), aim: css('--v-aim'), centre: css('--v-centre') };
  // deadband: the TV doesn't start turning while the aim is inside it
  if (ov.deadband && ov.deadband[0] !== null && ov.deadband[1] !== null) {
    const a = X(ov.deadband[0]), b = X(ov.deadband[1]);
    ctx.fillStyle = css('--v-band');
    ctx.fillRect(Math.min(a, b), 0, Math.abs(b - a), h);
  }
  // centre of the picture
  ctx.strokeStyle = col.centre;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 5]);
  ctx.beginPath(); ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h); ctx.stroke();
  ctx.setLineDash([]);
  const showPts = $('#show-pts').checked;
  for (const p of ov.people) {
    const c = p.target ? col.target : col.other;
    ctx.strokeStyle = c;
    ctx.lineWidth = p.target ? 3 : 1.5;
    const [x1, y1, x2, y2] = p.box;
    ctx.strokeRect(Math.min(X(x1), X(x2)), Y(y1), Math.abs(X(x2) - X(x1)), Y(y2) - Y(y1));
    ctx.fillStyle = c;
    ctx.font = '12px system-ui, sans-serif';
    ctx.fillText(`${Math.round(p.score * 100)}%`, Math.min(X(x1), X(x2)) + 3, Y(y1) + 13);
    if (showPts) {
      ctx.lineWidth = 2;
      for (const [i, j] of SKELETON) {
        const a = p.kpts[i], b = p.kpts[j];
        if (a[2] < 0.5 || b[2] < 0.5) continue;
        ctx.beginPath(); ctx.moveTo(X(a[0]), Y(a[1])); ctx.lineTo(X(b[0]), Y(b[1])); ctx.stroke();
      }
      for (const k of p.kpts) {
        if (k[2] < 0.5) continue;
        ctx.beginPath(); ctx.arc(X(k[0]), Y(k[1]), 2.5, 0, 2 * Math.PI); ctx.fill();
      }
    }
    // centre of mass: a ring with a cross
    const cx = X(p.com[0]), cy = Y(p.com[1]);
    ctx.strokeStyle = col.com;
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(cx, cy, 7, 0, 2 * Math.PI); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(cx - 11, cy); ctx.lineTo(cx + 11, cy); ctx.moveTo(cx, cy - 11); ctx.lineTo(cx, cy + 11); ctx.stroke();
  }
  // aim: where the TV is turning to face, with an arrow from the centre showing the turn
  if (ov.aim_x !== undefined && ov.aim_x !== null && ov.aim_x > -0.5 && ov.aim_x < 1.5) {
    const ax = X(ov.aim_x);
    ctx.strokeStyle = col.aim;
    ctx.fillStyle = col.aim;
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(ax, 0); ctx.lineTo(ax, h); ctx.stroke();
    if (Math.abs(ax - w / 2) > 6) {
      const y = 18, dir = Math.sign(ax - w / 2);
      ctx.beginPath(); ctx.moveTo(w / 2, y); ctx.lineTo(ax - dir * 8, y); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(ax, y); ctx.lineTo(ax - dir * 10, y - 6); ctx.lineTo(ax - dir * 10, y + 6); ctx.fill();
    }
  }
}
attachJog(document.querySelector('[data-motor="both"]').parentElement, 'both');

$('#form').addEventListener('submit', (e) => {
  e.preventDefault();
  const input = $('#line');
  if (input.value.trim()) {
    history.push(input.value);
    historyPos = history.length;
  }
  send(input.value);
  input.value = '';
});

$('#line').addEventListener('keydown', (e) => {
  if (e.key === 'ArrowUp' && historyPos > 0) {
    e.target.value = history[--historyPos];
    e.preventDefault();
  } else if (e.key === 'ArrowDown' && historyPos < history.length) {
    historyPos++;
    e.target.value = history[historyPos] ?? '';
    e.preventDefault();
  }
});
