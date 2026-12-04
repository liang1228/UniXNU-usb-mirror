// Exercise the production viewer with Chrome mouse events and write agent-readable evidence.
import { spawn } from 'node:child_process';
import { mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { setTimeout as sleep } from 'node:timers/promises';
import { parseArgs } from 'node:util';

const { values } = parseArgs({ options: {
  url: { type: 'string' }, scenario: { type: 'string' }, 'out-dir': { type: 'string' },
  chrome: { type: 'string', default: 'C:/Program Files/Google/Chrome/Application/chrome.exe' },
  help: { type: 'boolean' }, fixture: { type: 'boolean' },
  'wait-ms': { type: 'string', default: '15000' }, 'wait-start': { type: 'boolean' },
  'accept-already-after': { type: 'boolean' }, 'connection-id': { type: 'string' },
} });
if (values.help) {
  console.log('Usage: node verify_usb_mirror.mjs --url http://127.0.0.1:PORT/ --scenario FILE.json --out-dir DIR [--chrome EXE]');
  process.exit(0);
}
if (!/^http:\/\/127\.0\.0\.1:\d{1,5}\/?$/.test(values.url ?? '') || !values.scenario || !values['out-dir']) {
  throw new Error('Provide a local mirror URL, a scenario file and an evidence directory. See --help.');
}
const url = new URL(values.url).origin;
const out = resolve(values['out-dir']);
const scenario = JSON.parse(await readFile(values.scenario, 'utf8'));
const waitMs = Number(values['wait-ms']);
const expectedConnection = values['connection-id'] === undefined ? undefined : Number(values['connection-id']);
const { before, after, from, to, action = 'touch', region = [0, 0, 1, 1], maxDistance = 0.06,
  minPreviewFps, durationMs = 500, sampleMs = 3500 } = scenario;
const normalized = value => Number.isFinite(value) && value >= 0 && value <= 1;
const point = value => Array.isArray(value) && value.length === 2 && value.every(normalized);
if (!['touch', 'home'].includes(action) || (action === 'touch' && (!point(from) || !point(to))) ||
    !Array.isArray(region) || region.length !== 4 || !region.every(normalized) ||
    region[2] <= region[0] || region[3] <= region[1] || !(maxDistance > 0 && maxDistance <= 0.2) ||
    !(minPreviewFps > 0 && minPreviewFps <= 30) || !Number.isInteger(durationMs) || durationMs < 80 || durationMs > 1200 ||
    !Number.isInteger(sampleMs) || sampleMs < 2000 || sampleMs > 10000 ||
    !Number.isInteger(waitMs) || waitMs < 1000 || waitMs > 240000 ||
    (expectedConnection !== undefined && (!Number.isInteger(expectedConnection) || expectedConnection < 1))) {
  throw new Error('Invalid scenario action, coordinates, region, visual tolerance, FPS threshold or timing.');
}
const scenarioDir = dirname(resolve(values.scenario));
const references = await Promise.all([before, after].map(async path =>
  (await readFile(resolve(scenarioDir, path))).toString('base64')));

async function until(probe, label, timeoutMs = 8000) {
  const deadline = performance.now() + timeoutMs;
  do {
    const result = await probe();
    if (result) return result;
    await sleep(40);
  } while (performance.now() < deadline);
  throw new Error(`Timed out waiting for ${label}`);
}

async function request(path) {
  const response = await fetch(url + path, { signal: AbortSignal.timeout(2000) });
  if (!response.ok) throw new Error(`${path} returned HTTP ${response.status}`);
  return response;
}

await mkdir(out, { recursive: true });
const report = { passed: false, evidence: values.fixture ? 'simulated USB' : 'USB mirror session', action, checks: {}, fps: {}, screenshots: {} };
const profile = await mkdtemp(join(tmpdir(), 'violin-chrome-'));
let chrome, ws, cdp, control, connection;
let ownsControl = false;
const status = async () => (await request('/status')).json();
async function verify() {
  const startDeadline = performance.now() + waitMs;
  const capability = action === 'home' ? 'buttons' : 'touch';
  const ready = await until(async () => {
    const state = await status();
    if (expectedConnection !== undefined && (state.connection !== 'diagnostic' || state.connection_id !== expectedConnection)) {
      throw new Error('USB connection changed between steps.');
    }
    return state.connection === 'diagnostic' && state.input_capabilities?.[capability] &&
      state.wire_frames > (state.connection_start_wire_frames ?? 0) && state;
  }, `fresh video and ${capability} capability`, waitMs);
  if (ready.settings.control) throw new Error('Another viewer has already enabled control.');
  connection = ready.connection_id;
  report.connection_id = connection;
  report.resolution = [ready.width, ready.height];
  report.requested_max_fps = ready.settings.max_fps;

  chrome = spawn(values.chrome, ['--headless=new', '--remote-debugging-port=0', '--no-first-run',
    '--window-size=1280,900', `--user-data-dir=${profile}`, 'about:blank'], { stdio: 'ignore', windowsHide: true });
  let launchError;
  chrome.on('error', error => { launchError = error; });
  const port = await until(async () => {
    if (launchError) throw launchError;
    try { return Number((await readFile(join(profile, 'DevToolsActivePort'), 'utf8')).split('\n')[0]); }
    catch (error) { if (error.code !== 'ENOENT') throw error; }
  }, 'Chrome DevTools');
  const tabs = await (await fetch(`http://127.0.0.1:${port}/json/list`, { signal: AbortSignal.timeout(2000) })).json();
  ws = new WebSocket(tabs.find(tab => tab.type === 'page').webSocketDebuggerUrl);
  await new Promise((ok, fail) => {
    const timer = setTimeout(() => fail(new Error('Chrome debugging connection timed out')), 5000);
    ws.addEventListener('open', () => { clearTimeout(timer); ok(); }, { once: true });
    ws.addEventListener('error', () => { clearTimeout(timer); fail(new Error('Chrome debugging connection failed')); }, { once: true });
  });
  let sequence = 0;
  const pending = new Map();
  ws.addEventListener('message', ({ data }) => {
    const message = JSON.parse(data);
    pending.get(message.id)?.(message);
  });
  cdp = (method, params = {}) => new Promise((ok, fail) => {
    const id = ++sequence;
    const timer = setTimeout(() => { pending.delete(id); fail(new Error(`${method} timed out`)); }, 5000);
    pending.set(id, message => {
      pending.delete(id);
      clearTimeout(timer);
      if (message.error) fail(new Error(message.error.message));
      else ok(message.result);
    });
    ws.send(JSON.stringify({ id, method, params }));
  });
  async function evaluate(expression) {
    const result = await cdp('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true });
    if (result.exceptionDetails) throw new Error(result.exceptionDetails.exception?.description ?? result.exceptionDetails.text);
    return result.result.value;
  }
  await cdp('Page.navigate', { url });
  await until(() => evaluate('window.screenPreviewStats?.().painted > 0 && !document.getElementById("control").disabled'), 'drawn preview');
  control = payload => evaluate(`(async () => {
    const response = await fetch('/control', {method:'POST', headers:{'Content-Type':'application/json',
      'X-Screen-Token':TOKEN}, body:JSON.stringify(${JSON.stringify(payload)}), signal:AbortSignal.timeout(2000)});
    if (!response.ok) throw new Error((await response.json()).error);
    return response.json();
  })()`);

  const referenceDistance = await evaluate(`(async () => {
    const [x0,y0,x1,y1] = ${JSON.stringify(region)};
    const sample = document.createElement('canvas'); sample.width = 64; sample.height = 64;
    const ctx = sample.getContext('2d', {willReadFrequently:true});
    function pixels(source) {
      ctx.drawImage(source, x0*source.width,y0*source.height,(x1-x0)*source.width,(y1-y0)*source.height,0,0,64,64);
      return ctx.getImageData(0,0,64,64).data;
    }
    function distance(a, b) {
      let sum = 0;
      for (let i=0; i<a.length; i+=4) {
        sum += Math.abs(a[i]-b[i])+Math.abs(a[i+1]-b[i+1])+Math.abs(a[i+2]-b[i+2]);
      }
      return sum / (64*64*3*255);
    }
    const refs = await Promise.all(${JSON.stringify(references)}.map(async encoded => {
      const image = await createImageBitmap(new Blob([Uint8Array.from(atob(encoded), c => c.charCodeAt(0))]));
      try { return pixels(image); } finally { image.close(); }
    }));
    window.verifyMirrorVisual = () => {
      const actual = pixels(document.getElementById('screen'));
      return {before:distance(actual,refs[0]),after:distance(actual,refs[1])};
    };
    return distance(...refs);
  })()`);
  report.reference_distance = referenceDistance;
  if (referenceDistance <= 2 * maxDistance) throw new Error('The two reference images are too similar in the selected region.');
  const canvasPng = 'document.getElementById("screen").toDataURL("image/png").split(",")[1]';
  async function screenshot(name, png) {
    png ??= await evaluate(canvasPng);
    const path = join(out, `${name}.png`);
    await writeFile(path, Buffer.from(png, 'base64'));
    report.screenshots[name] = path;
  }
  async function connectedStatus() {
    const state = await status();
    if (state.connection !== 'diagnostic' || state.connection_id !== connection || state.preview_error) {
      throw new Error(state.preview_error ?? 'USB mirror disconnected during validation.');
    }
    return state;
  }
  async function telemetry() {
    const previous = (await connectedStatus()).usb_status?.sequence ?? 0;
    await control({ action: 'telemetry' });
    return until(async () => {
      const value = (await connectedStatus()).usb_status;
      return value?.sequence > previous && value;
    }, 'a fresh device status reply', 3000);
  }

  const liveVisual = () => evaluate('({ visual: verifyMirrorVisual(), painted: screenPreviewStats().painted })');
  const matches = (visual, which) => visual[which] <= maxDistance &&
    visual[which === 'before' ? 'after' : 'before'] > maxDistance;
  let initial = await liveVisual();
  do {
    await connectedStatus();
    const next = await until(async () => {
      const frame = await liveVisual();
      return frame.painted >= initial.painted + 3 && frame;
    }, 'three fresh preview frames', 2000);
    report.visual_before = [initial.visual, next.visual];
    report.checks.expected_before = report.visual_before.every(value => matches(value, 'before'));
    report.already_at_target = Boolean(values['accept-already-after']) &&
      report.visual_before.every(value => matches(value, 'after'));
    initial = next;
  } while (values['wait-start'] && !report.checks.expected_before && !report.already_at_target && performance.now() < startDeadline);
  await screenshot('before');
  if (report.already_at_target) return;
  if (!report.checks.expected_before) throw new Error('Expected starting screen is absent. No input sent.');
  const usbBefore = await telemetry();
  if (!usbBefore.configured || !usbBefore.dtr || !usbBefore.streaming) throw new Error('Device does not report an active USB stream.');
  await evaluate('document.getElementById("control").click()');
  ownsControl = true;
  await until(async () => (await connectedStatus()).settings.control, 'control opt-in');
  const selector = action === 'home' ? '[data-key="home"]' : '#display';
  const bounds = await until(() => evaluate(`(() => {
    const target = document.querySelector(${JSON.stringify(selector)});
    const {left,top,width,height} = target.getBoundingClientRect();
    return !target.disabled && width > 0 && height > 0 && {left,top,width,height};
  })()`), 'enabled input target');

  const streamStart = await connectedStatus();
  const paintStart = await evaluate('screenPreviewStats().painted');
  const started = performance.now();
  const [startX, startY] = action === 'home' ? [0.5, 0.5] : from;
  const [endX, endY] = action === 'home' ? [0.5, 0.5] : to;
  function mouse(type, progress) {
    const x = bounds.left + (startX+(endX-startX)*progress)*bounds.width;
    const y = bounds.top + (startY+(endY-startY)*progress)*bounds.height;
    return cdp('Input.dispatchMouseEvent', { type, x, y,
      button: 'left', buttons: type === 'mouseReleased' ? 0 : 1,
      clickCount: type === 'mouseMoved' ? 0 : 1 });
  }
  report.input_attempted = true;
  await mouse('mousePressed', 0);
  if (startX !== endX || startY !== endY) {
    const moves = Math.ceil(durationMs / 45);
    for (let i = 1; i <= moves; i++) {
      await sleep(Math.max(0, started + durationMs*i/moves - performance.now()));
      await mouse('mouseMoved', i/moves);
    }
  }
  await sleep(Math.max(0, started + durationMs - performance.now()));
  await mouse('mouseReleased', 1);
  const gestureEnd = await connectedStatus();
  const paintGestureEnd = await evaluate('screenPreviewStats().painted');
  const gestureSeconds = (performance.now() - started) / 1000;
  const matchDeadline = started + sampleMs;
  let firstMatch;
  do {
    const { visual, painted, png } = await evaluate(`(() => {
      const visual = verifyMirrorVisual();
      const painted = screenPreviewStats().painted;
      return {visual, painted, png: visual.after <= ${maxDistance} && visual.before > ${maxDistance}
        && painted >= ${firstMatch === undefined ? 'Infinity' : firstMatch.painted + 2} ? ${canvasPng} : null};
    })()`);
    report.visual_after = visual;
    if (png) {
      report.visual_response_ms = firstMatch.ms;
      await screenshot('after', png);
      break;
    }
    if (!matches(visual, 'after')) firstMatch = undefined;
    else firstMatch ??= {painted, ms: Math.round(performance.now()-started)};
    await sleep(45);
  } while (performance.now() < matchDeadline);
  if (!report.screenshots.after) await screenshot('after');
  await sleep(Math.max(0, matchDeadline - performance.now()));
  const streamEnd = await connectedStatus();
  const paintEnd = await evaluate('screenPreviewStats().painted');
  const seconds = (performance.now() - started) / 1000;
  const usbAfter = await telemetry();
  report.device = { before: usbBefore, after: usbAfter, touch_delta: usbAfter.touch-usbBefore.touch,
    buttons_delta: usbAfter.buttons-usbBefore.buttons };
  report.fps = { sample_seconds: seconds, usb_received: (streamEnd.wire_frames-streamStart.wire_frames)/seconds,
    browser_drawn: (paintEnd-paintStart)/seconds, min_browser_drawn: minPreviewFps,
    gesture_seconds: gestureSeconds, gesture_usb_received: (gestureEnd.wire_frames-streamStart.wire_frames)/gestureSeconds,
    gesture_browser_drawn: (paintGestureEnd-paintStart)/gestureSeconds,
    wire_errors: streamEnd.wire_errors-streamStart.wire_errors,
    preview_drops: streamEnd.preview_drops-streamStart.preview_drops };
  const evidenceKey = action === 'home' ? 'device_button_events' : 'device_touch_events';
  const inputDelta = action === 'home' ? report.device.buttons_delta : report.device.touch_delta;
  report.checks[evidenceKey] = inputDelta >= 2 && usbAfter.errors === usbBefore.errors;
  report.checks.expected_after = Number.isInteger(report.visual_response_ms);
  report.checks.preview_fps = report.fps.browser_drawn >= minPreviewFps;
  report.checks.wire_integrity = report.fps.wire_errors === 0;
  report.checks.gesture_preview_fps = report.fps.gesture_browser_drawn >= minPreviewFps;
  report.passed = Object.values(report.checks).every(Boolean);
}
try {
  await verify();
} catch (error) {
  report.error = String(error.message);
} finally {
  if (ownsControl) {
    try {
      if ((await status()).connection_id === connection) {
        await control({ action: 'control', enabled: false });
        report.checks.control_disabled = !(await status()).settings.control;
        report.passed &&= report.checks.control_disabled;
      } else { report.checks.control_disabled = false; report.passed = false; }
    } catch (error) { report.cleanup_error = error.message; report.passed = false; }
  }
  ws?.close();
  if (chrome?.pid && chrome.exitCode === null) {
    const ended = new Promise(ok => chrome.once('close', ok));
    chrome.kill();
    await ended;
  }
  await rm(profile, { recursive: true, force: true, maxRetries: 5 }).catch(() => {});
  await writeFile(join(out, 'report.json'), JSON.stringify(report, null, 2) + '\n');
  console.log(JSON.stringify(report));
}
process.exitCode = report.passed || report.already_at_target ? 0 : 1;
