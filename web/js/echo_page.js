// echo.html: signals off the walls mislead `gnss multi-antenna` on a simulated flight between towers; a switch leaves them out (--reflections drop).
import { angleBetween, rotation } from './attitude_search.js';
import { drawChart } from './attitudeview.js';
import { COLORS, makeCityView } from './cityview.js';
import { buildMultiAntennaCommand } from './commands.js';
import { wireView } from './droneview.js';
import { attitudeAt, CITY_SAMPLE, parseFlight, parseLeft } from './flight_data.js';
import { $, $$, currentLang, readHash, run, sample, setLanguage, setupLanguage, t, text, writeHash } from './showcase.js';

const I18N = {
  ja: {
    navProp: '電波伝搬シミュレーター', navAntennas: 'ドローンの傾き当て', navDrone: 'ドローンの姿勢計算', navGui: 'フル機能GUI', navDocs: '使い方',
    pageTitle: 'ビルではね返った電波を見破る | libgnss++', title: 'ビルではね返った電波を見破る',
    lead: 'ドローンは、衛星の電波が4つのアンテナに届く時間差から、自分の傾きと向きを計算します。ビルの谷間では、壁ではね返って遠回りした電波も届き、計算が狂います。',
    straight: 'まっすぐ届く電波', echo: '壁ではね返った電波', tower: 'ビル', satellite: '衛星', antennas: 'アンテナ',
    straightNote: '来た方向が正しいので、姿勢も正しく出ます。', echoNote: '山びこと同じです。遠回りした電波を「まっすぐ来た」と思い込み、姿勢を間違えます。',
    keepAll: '全部の電波で計算', dropThem: 'はね返りを外して計算', switchLabel: '計算のしかた', offAll: '姿勢のずれ', none: '計算待ち', noneNote: 'この時刻は姿勢が決まっていません。',
    truthArrow: '機体：本当の姿勢', solvedArrow: '枠：計算した姿勢', direct: 'まっすぐ', bounced: 'はね返り', cut: '外した',
    fine: 'ほぼ正しい姿勢です', wrong: 'はね返りにだまされた', saved: '外したので、ほぼ正しい姿勢です', saveTry: '外してみる',
    play: '▶ 再生', pause: '❚❚ 停止', jump: '大きく狂う場面へ', hint: 'ドラッグで回す・ホイールか2本指で拡大',
    chartTitle: '姿勢のずれ', result: 'この飛行での最大のずれ', computing: 'このブラウザで計算中…', failed: '計算できませんでした: {msg}', took: '2通りの計算は、このブラウザで{s}秒でした。',
    manyTitle: '別の街で200回飛ばすと', many: '10°以上狂った飛行は、全部の電波で計算すると74回、はね返りを外すと3回でした（香港とシンガポールの街での模擬飛行、アンテナ4本とIMU）。0回にはなりません。',
    command: '同じ計算をするコマンド', noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。数字とグラフだけを表示します。',
    caveat: 'すべてシミュレーションです。飛行、衛星の電波、壁での反射、受信機、IMUは作ったもので、実際のドローンは飛んでいません。大きく狂う飛行を選んでいます。はね返りを外す機能は実験的で、実際の街ではまだ確かめていません。計算はブラウザの中の gnss multi-antenna が行います。電波の動きは大幅に遅く描いています。',
    credits: '建物：国土交通省 Project PLATEAU（東京都新宿区）を加工して作成、CC BY 4.0。窓・道路・車・木と、そのまわりの街並みは想像です。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    navProp: 'Radio propagation', navAntennas: 'Drone attitude from waves', navDrone: 'Drone attitude solver', navGui: 'Full GUI', navDocs: 'How it works',
    pageTitle: 'Catching signals that bounce off buildings | libgnss++', title: 'Catching signals that bounce off buildings',
    lead: 'A drone works out its tilt and heading from the delays of satellite signals between its four antennas. Between towers, signals also arrive by a detour off the walls and spoil the result.',
    straight: 'A signal that comes straight', echo: 'A signal off a wall', tower: 'tower', satellite: 'satellite', antennas: 'antennas',
    straightNote: 'It comes from where the satellite is, so the attitude comes out right.', echoNote: 'Like an echo. Taken for a straight one, it tilts the result the wrong way.',
    keepAll: 'Use every signal', dropThem: 'Leave out the echoes', switchLabel: 'How to compute', offAll: 'Attitude error', none: 'waiting', noneNote: 'No attitude at this moment.',
    truthArrow: 'Drone: truth', solvedArrow: 'Frame: computed', direct: 'straight', bounced: 'off a wall', cut: 'left out',
    fine: 'Close to the truth', wrong: 'Fooled by the echoes', saved: 'Close to the truth without the echoes', saveTry: 'Leave out the echoes',
    play: '▶ Play', pause: '❚❚ Pause', jump: 'Go to where it goes wrong', hint: 'drag to turn · wheel or two fingers to zoom',
    chartTitle: 'Attitude error', result: 'Largest error on this flight', computing: 'Computing in your browser…', failed: 'Could not compute: {msg}', took: 'Both computations took {s} s in this browser.',
    manyTitle: '200 flights in other cities', many: 'More than 10° wrong at some point: 74 flights with every signal, 3 with the echoes left out (simulated in Hong Kong and Singapore, four antennas and an IMU). Not zero.',
    command: 'The command for the same computation', noWebgl: 'This browser cannot draw in 3D (WebGL). Only the numbers and the chart are shown.',
    caveat: 'All of it is simulated: the flight, the satellite signals, the reflections, the receivers and the IMU. No real drone flew. The flight was chosen because it goes wrong. Leaving out echoes is experimental and not yet tried in a real city. The computation is gnss multi-antenna itself, running in the browser. The signals are drawn far slower than real.',
    credits: 'Buildings: MLIT Project PLATEAU (Shinjuku, Tokyo), modified, CC BY 4.0. Windows, streets, cars, trees and the town around them are made up. 3D drawing: three.js (MIT licence).',
  },
};
const [START, END, BAD] = [8, 33.5, 10]; // s of the recording that are shown; more than BAD degrees counts as fooled
const OPEN = 18; // a little before the echoes win
const KINDS = ['keep', 'drop'], COLOR = { keep: COLORS.fooled, drop: COLORS.cleaned };
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`; // since START
const degrees = (v) => `${v.toFixed(v < 10 ? 1 : 0)}°`;

let [scene, view, kind, time, playing, stamp, queued, problem, seconds, slow] = [null, null, 'keep', START, false, 0, false, null, 0, 0];
const results = {}; // keep, drop: { flight, errors: { t, value }, max, left, commandLine }

const truthAt = (s) => scene.R[Math.max(0, Math.min(scene.R.length - 1, Math.round(s / scene.step)))];
async function compute(name) {
  const cmd = buildMultiAntennaCommand({ ...CITY_SAMPLE, imu: 'city_imu.csv', out: 'attitude.csv', reflections: name, left: name === 'drop' ? 'left_out.csv' : null });
  const files = new Map(await Promise.all(cmd.inputs.map(async (n) => [n, await sample(n)]))); const ran = await run(cmd, files); seconds = Math.max(seconds, ran.elapsedMs / 1000);
  const flight = parseFlight('attitude.csv', text(ran.outputs.get('attitude.csv'))); flight.t = flight.t.map((s) => s - scene.tow);
  const errors = { t: flight.t, value: flight.t.map((s, i) => angleBetween(rotation(flight.roll[i], flight.pitch[i], flight.heading[i]), truthAt(s))) };
  results[name] = { flight, errors, max: Math.max(...errors.value.filter((_, i) => flight.t[i] >= START && flight.t[i] <= END)), left: name === 'drop' ? parseLeft(text(ran.outputs.get('left_out.csv')), scene.tow) : null, commandLine: cmd.commandLine };
  labels(); redraw();
}

function labels() {
  $('#play').textContent = t(playing ? 'pause' : 'play'); for (const b of $$('#switch button')) b.setAttribute('aria-pressed', String(b.dataset.kind === kind)); document.body.dataset.kind = kind;
  for (const name of KINDS) $(`#max-${name}`).textContent = results[name] ? degrees(results[name].max) : '…'; const done = KINDS.every((n) => results[n]);
  $('#status').textContent = problem ? t('failed', { msg: problem }) : done ? t('took', { s: seconds.toFixed(1) }) : t('computing'); $('#status').classList.toggle('error', Boolean(problem)); $('#cmdline').textContent = results[kind] ? results[kind].commandLine : ''; $('#jump').disabled = !results.keep;
}
const save = () => writeHash({ drop: kind === 'drop' ? 1 : '', t: playing ? '' : time.toFixed(1), lang: currentLang() });

function redraw() { if (!queued) { queued = true; requestAnimationFrame(frame); } }
function frame(now) {
  queued = false; const took = now - stamp, dt = Math.min(0.1, Math.max(0, took / 1000)); stamp = now; if (playing && view) { slow = took > 45 ? slow + 1 : Math.max(0, slow - 1); if (slow > 12) { slow = 0; view.easier(); } } if (playing) { time += dt; if (time >= END) time = START; } if (!scene) return;
  const got = results[kind], solved = got ? attitudeAt(got.flight, time) : null, off = solved ? angleBetween(solved.R, truthAt(time)) : null, fooled = off !== null && off > BAD;
  if (view) { const n = view.draw({ t: time, solved: solved && solved.R, color: COLOR[kind], left: got && got.left }); for (const key of ['direct', 'bounced', 'cut']) $(`#n-${key}`).textContent = String(n[key]); }
  $('#off').textContent = off === null ? '–' : degrees(off); $('#verdict').textContent = !got ? t('computing') : off === null ? t('noneNote') : fooled ? t('wrong') : t(kind === 'drop' ? 'saved' : 'fine'); $('#meter').classList.toggle('fooled', fooled); $('#try').hidden = !(fooled && kind === 'keep');
  $('#seek').value = String(time); $('#clock').textContent = `${clock(time - START)} / ${clock(END - START)}`;
  const series = KINDS.filter((name) => results[name]).map((name) => ({ ...results[name].errors, sigma: null, color: name === 'keep' ? '#ff6fb5' : '#3df0c0', now: name === kind ? off : null })); if (series.length) drawChart($('#chart'), { series, start: START, end: END, time, clock, floor: 0, gap: (every) => 0.35 + 0.1 * (every - 1) });
  if (playing) redraw();
}
function setPlaying(on) { playing = on; stamp = performance.now(); labels(); if (!on) save(); redraw(); }
function seek(to) { time = Math.min(END, Math.max(START, to)); redraw(); }
function choose(name) { kind = name; labels(); if (!playing) save(); redraw(); }

async function main() {
  const hash = readHash(); setupLanguage(I18N, hash.lang); if (hash.drop === '1') kind = 'drop'; labels();
  $('#play').addEventListener('click', () => setPlaying(!playing)); for (const b of $$('#switch button')) b.addEventListener('click', () => choose(b.dataset.kind)); $('#try').addEventListener('click', () => choose('drop'));
  $('#seek').addEventListener('input', (e) => { if (playing) setPlaying(false); seek(Number(e.target.value)); }); $('#seek').addEventListener('change', save);
  $('#jump').addEventListener('click', () => { const { t: at, value } = results.keep.errors, first = value.findIndex((v, i) => v > BAD && at[i] >= START); choose('keep'); seek((first < 0 ? START : at[first]) - 1.5); if (!playing) setPlaying(true); });
  $('#chart').addEventListener('click', (e) => { const r = $('#chart').getBoundingClientRect(); seek(START + ((e.clientX - r.left - 48) / (r.width - 56)) * (END - START)); if (!playing) save(); });
  for (const b of $$('[data-lang]')) b.addEventListener('click', () => { setLanguage(b.dataset.lang); labels(); redraw(); if (!playing) save(); }); window.addEventListener('resize', redraw);
  try {
    scene = JSON.parse(await (await sample('city_scene.json')).text());
    try { view = makeCityView($('#scene'), scene, { slim: window.matchMedia('(pointer: coarse)').matches }); wireView($('#scene'), view, redraw); } catch (error) { console.warn(error); view = null; $('#stage').hidden = true; $('#no-webgl').hidden = false; }
    const from = Number(hash.t); if (hash.t && Number.isFinite(from)) seek(from); else { seek(OPEN); if (!window.matchMedia('(prefers-reduced-motion: reduce)').matches) setPlaying(true); }
    await Promise.all(KINDS.map(compute));
  } catch (error) { console.warn(error); problem = error.message; labels(); }
}

main();
