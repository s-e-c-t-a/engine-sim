'use strict';

const $ = id => document.getElementById(id);
const token = document.querySelector('meta[name="stand-token"]').content;
const motor = $('engine').getContext('2d');
const scope = $('waves').getContext('2d');
const pedal = $('pedal');
const manual = ['ignition_on', 'starter', 'fuel', 'load_nm', 'throttle'];
const lamps = ['#78e2d8', '#a3e984', '#aaa9ff', '#6bcfff'];
let snapshot = null;
let posting = false;
let connected = false;
let pedalHeld = false;
let pendingPedal = null;
let motorTime = -1, scopeTime = -1;
let audioContext = null;
let sound = false;
let audioEpoch = -1;
let cursor = 0;
let nextAudio = 0;
const pendingAudio = new Set();

function circle(ctx, x, y, r, fill) {
    ctx.fillStyle = fill;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fill();
}

function drawMotor(f) {
    const c = motor;
    c.clearRect(0, 0, c.canvas.width, c.canvas.height);
    c.font = '17px system-ui';
    c.fillStyle = '#bdcbd6';
    c.fillText(`Фаза модели ${f.angle.toFixed(1)}°  ·  Нагрузка ${f.load_nm.toFixed(1)} Н·м`, 18, 24);
    for (let i = 0; i < 4; ++i) {
        const x = 95 + 190 * i, head = 63, shaft = 268;
        const y = shaft - f.piston_mm[i] * 1.12;
        const phi = (90 - f.angle + (i === 0 || i === 3 ? 0 : 180)) * Math.PI / 180;
        const px = x + 42.34 * Math.cos(phi), py = shaft - 42.34 * Math.sin(phi);
        const bit = 1 << i;
        const heat = Math.max(0, Math.min(0.9, (f.pressure_kpa[i] - 100) / 1600));
        c.fillStyle = '#223344';
        c.fillRect(x - 56, head, 112, 148);
        c.fillStyle = `rgba(255,151,60,${heat})`;
        c.fillRect(x - 51, head, 102, Math.max(0, y - head));
        circle(c, x, shaft, 47, '#263849');
        c.strokeStyle = '#8caebf';
        c.lineWidth = 8;
        c.beginPath(); c.moveTo(x, y + 12); c.lineTo(px, py); c.stroke();
        circle(c, px, py, 8, '#d7edf6');
        c.fillStyle = '#8ea8b9';
        c.fillRect(x - 51, y, 102, 18);
        circle(c, x - 21, 50, 6, f.injectors & bit ? lamps[3] : '#334b5a');
        circle(c, x + 21, 50, 6, f.burn & bit ? '#ffc479' : f.coils & bit ? lamps[2] : '#334b5a');
        c.fillStyle = '#e1edf5';
        c.fillText(`${i + 1} · ${Math.round(f.pressure_kpa[i])} кПа`, x - 49, 203);
    }
}

function drawWaves(s) {
    const c = scope, width = c.canvas.width, height = c.canvas.height;
    const windowUs = 1000 * Number($('zoom').value);
    const left = 145, right = width - 18;
    const end = s.t_us, start = end - windowUs;
    const x = t => left + (t - start) * (right - left) / windowUs;
    c.clearRect(0, 0, width, height);
    c.font = '15px system-ui';
    for (let i = 0; i <= 4; ++i) {
        const gridX = left + i * (right - left) / 4;
        c.strokeStyle = '#293745';
        c.lineWidth = 1;
        c.beginPath(); c.moveTo(gridX, 13); c.lineTo(gridX, height - 24); c.stroke();
        c.fillStyle = '#b5c5d1';
        const label = (i - 4) * windowUs / 4000;
        c.fillText(i === 4 ? '0 мс' : String(label), gridX - (i === 4 ? 31 : 5), height - 5);
    }
    const lines = ['ДПКВ', 'Синхронизация', ...[1, 2, 3, 4].map(i => `Катушка ${i}`),
                   ...[1, 2, 3, 4].map(i => `Форсунка ${i}`)];
    for (let i = 0; i < lines.length; ++i) {
        const top = 18 + 30 * i, color = lamps[Math.min(i, 2) + (i >= 6 ? 1 : 0)];
        c.fillStyle = color;
        c.fillText(lines[i], 10, top + 15);
        const y = level => top + (level & (1 << i) ? 2 : 18);
        let last = null, previous = start;
        c.strokeStyle = color;
        c.lineWidth = 1.6;
        c.beginPath();
        for (const [t, mask] of s.waveform) {
            if (t <= start) {
                last = mask;
                continue;
            }
            if (last === null) {
                c.moveTo(x(t), y(mask));
            } else {
                c.moveTo(x(Math.max(start, previous)), y(last));
                c.lineTo(x(t), y(last));
                c.lineTo(x(t), y(mask));
            }
            last = mask;
            previous = t;
        }
        if (last !== null) {
            c.moveTo(x(previous), y(last));
            c.lineTo(right, y(last));
        }
        c.stroke();
    }
}

function muteScheduled() {
    for (const source of pendingAudio) source.stop();
    pendingAudio.clear();
    nextAudio = 0;
}

function consumeAudio(s) {
    if (s.audio_epoch !== audioEpoch) {
        muteScheduled();
        audioEpoch = s.audio_epoch;
    }
    if (!sound || !s.audio_ready || audioContext.state !== 'running') {
        muteScheduled();
        return;
    }
    if (!s.audio.length) return;
    const now = audioContext.currentTime;
    if (s.audio[0][0] > cursor + 1 || nextAudio > now + 0.22) muteScheduled();
    if (nextAudio <= now) nextAudio = now + 0.045;
    for (const [seq, pcm] of s.audio) {
        if (seq <= cursor) continue;
        cursor = seq;
        const bytes = atob(pcm);
        const buffer = audioContext.createBuffer(1, bytes.length / 2, s.audio_hz);
        const samples = buffer.getChannelData(0);
        for (let i = 0; i < samples.length; ++i) {
            const word = bytes.charCodeAt(2 * i) | bytes.charCodeAt(2 * i + 1) << 8;
            samples[i] = (word < 32768 ? word : word - 65536) / 32768;
        }
        const source = audioContext.createBufferSource();
        source.buffer = buffer;
        source.connect(audioContext.destination);
        source.onended = () => { pendingAudio.delete(source); source.disconnect(); };
        source.start(nextAudio);
        pendingAudio.add(source);
        nextAudio += buffer.duration;
    }
}

function controls() {
    const s = snapshot;
    const locked = !connected || posting || !s || s.done || !!s.error;
    $('run').disabled = locked;
    $('run').textContent = s && s.running ? 'Пауза' : 'Пуск времени';
    $('step').disabled = $('step10').disabled = locked || s.running || s.busy;
    $('speed').disabled = locked;
    for (const key of manual) $(key).disabled = locked || s.scripted;
    pedal.disabled = !connected || !s?.pedal_available || s.scripted || !s.running ||
        !s.inputs.ignition_on || s.done || !!s.error;
    if (pedal.disabled && pedalHeld) setPedal(false);
}

function setPedal(held) {
    if (held === pedalHeld || (held && pedal.disabled)) return;
    pedalHeld = held;
    pedal.setAttribute('aria-pressed', String(held));
    pendingPedal = held;
    sendPedal();
}

function sendPedal() {
    if (pendingPedal === null || posting || !connected) return;
    const pressed = pendingPedal;
    pendingPedal = null;
    command({pedal_pressed: pressed});
}

async function command(changes) {
    if (posting || !connected) return;
    posting = true;
    controls();
    $('error').textContent = '';
    try {
        const response = await fetch('/api/control', {
            method: 'POST', headers: {'Content-Type': 'application/json', 'X-Stand-Token': token},
            body: JSON.stringify(changes),
            keepalive: changes.pedal_pressed === false,
        });
        if (!response.ok) throw new Error((await response.json()).error);
        if (changes.running === false || (changes.speed != null && changes.speed !== 100)) muteScheduled();
    } catch (err) {
        $('error').textContent = err.message;
    } finally {
        posting = false;
        controls();
        sendPedal();
    }
}

function update(s) {
    const f = s.frame;
    $('profile').textContent = s.profile;
    $('time').value = (s.t_us / 1e6).toFixed(4);
    $('rpm').value = Math.round(f.rpm);
    $('ecuRpm').value = f.sync ? f.ecu_rpm : '—';
    $('map').value = f.map_kpa.toFixed(1);
    $('widebandLambda').value = f.wideband_lambda?.toFixed(2) ?? '—';
    document.querySelectorAll('[data-pedal]').forEach(element => { element.hidden = !s.pedal_available; });
    document.querySelectorAll('[data-air]').forEach(element => { element.hidden = f.air_source == null; });
    if (f.air_source != null) {
        $('throttleApplied').value = (100 * f.throttle).toFixed(1);
        const mapFaults = {load_circuit_low: 'Низкий сигнал', load_circuit_high: 'Высокий сигнал'};
        $('mapMeasured').value = f.map_sensor?.toFixed(2) ?? mapFaults[f.air_input_fault] ?? '—';
        $('mapVoltage').value = f.map_v.toFixed(3);
        $('iat').value = f.iat_c.toFixed(1);
        $('airMass').value = f.air_mg.toFixed(2);
        $('cycleFuel').value = f.cycle_fuel_mg.toFixed(2);
    }
    document.querySelectorAll('[data-idle]').forEach(element => { element.hidden = f.idle_bypass == null; });
    if (f.idle_bypass != null) {
        $('idleBypass').value = (100 * f.idle_bypass).toFixed(1);
        $('idleTarget').value = f.idle_target_rpm;
        $('overrunCut').value = f.overrun_cut ? 'Активна' : 'Нет';
    }
    $('rail').value = f.rail_kpa.toFixed(1);
    $('dose').value = f.fuel_mg.toFixed(1);
    $('sync').value = f.sync ? 'Захват' : 'Поиск';
    $('state').textContent = s.error ? 'Виртуальное время остановлено' : s.done ? 'Прогон завершён' : s.running
        ? `Расчёт · ${s.actual_speed.toFixed(0)}% от реального времени`
        : s.busy ? 'Завершается шаг…' : 'Пауза';
    if (s.error) $('error').textContent = s.error;
    $('audioInfo').textContent = !sound ? 'Звук выхлопа при 100%' : s.audio_ready ? 'Звук включён' : 'Тишина на паузе или при замедлении';
    $('manual').hidden = s.scripted;
    $('guide').textContent = s.scripted
        ? 'Автосценарий: стартер 0–1,5 с, нагрузка 2,1–2,7 с, отсечка на 3 с.'
        : `Насос: ${f.pump ? 'вкл' : 'выкл'}. Включите зажигание и стартер, пустите время. После запуска снимите стартер.`;
    if (!posting) {
        for (const key of manual) {
            const control = $(key);
            if (control.type === 'checkbox') control.checked = s.inputs[key];
            else if (document.activeElement !== control) control.value = key === 'throttle' ? 100 * s.inputs[key] : s.inputs[key];
        }
        if (document.activeElement !== $('speed')) $('speed').value = s.speed;
    }
    controls();
    if (f.t !== motorTime) {
        drawMotor(f);
        motorTime = f.t;
    }
    if (s.t_us !== scopeTime) {
        drawWaves(s);
        scopeTime = s.t_us;
    }
    consumeAudio(s);
}

async function poll() {
    const timeout = new AbortController();
    const timer = setTimeout(() => timeout.abort(), 2000);
    try {
        const url = sound ? `/api/state?audio_after=${cursor}` : '/api/state';
        const response = await fetch(url, {cache: 'no-store', signal: timeout.signal});
        if (!response.ok) throw new Error('Панель недоступна');
        snapshot = await response.json();
        connected = true;
        update(snapshot);
        sendPedal();
    } catch (err) {
        connected = false;
        motorTime = scopeTime = -1;
        muteScheduled();
        $('state').textContent = 'Нет связи со стендом';
        controls();
    } finally {
        clearTimeout(timer);
        setTimeout(poll, 35);
    }
}

$('run').onclick = () => command({running: !snapshot.running});
$('step').onclick = () => command({steps: 1});
$('step10').onclick = () => command({steps: 100});
$('speed').onchange = e => command({speed: e.target.valueAsNumber});
$('zoom').onchange = () => { if (snapshot) drawWaves(snapshot); };
pedal.onpointerdown = e => {
    if (e.button !== 0 || !e.isPrimary || pedal.disabled) return;
    pedal.setPointerCapture(e.pointerId);
    setPedal(true);
};
pedal.onpointerup = pedal.onpointercancel = pedal.onlostpointercapture = e => {
    if (e.isPrimary) setPedal(false);
};
pedal.onkeydown = e => {
    if (e.code !== 'Space' && e.code !== 'Enter') return;
    e.preventDefault();
    if (!e.repeat) setPedal(true);
};
pedal.onkeyup = e => {
    if (e.code !== 'Space' && e.code !== 'Enter') return;
    e.preventDefault();
    setPedal(false);
};
pedal.onblur = () => setPedal(false);
window.addEventListener('blur', () => setPedal(false));
window.addEventListener('pagehide', () => setPedal(false));
for (const key of manual) {
    $(key).onchange = e => command({[key]: e.target.type === 'checkbox' ? e.target.checked :
                                  e.target.valueAsNumber / (key === 'throttle' ? 100 : 1)});
}
$('sound').onclick = async () => {
    try {
        if (!sound) {
            audioContext ||= new AudioContext();
            await audioContext.resume();
            cursor = 0;
        } else {
            muteScheduled();
        }
        sound = !sound;
        $('sound').setAttribute('aria-pressed', String(sound));
        $('sound').textContent = sound ? 'Выключить звук' : 'Включить звук';
    } catch (err) {
        $('error').textContent = `Не удалось открыть звук: ${err.message}`;
    }
};
poll();
