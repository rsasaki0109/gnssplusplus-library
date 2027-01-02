// Unit tests for the browser app's pure modules (no wasm needed):
//   node --test web/test/web_app.test.mjs
import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import {
  buildCanyonCommands, buildConvertCommand, buildInfoCommand, buildPostCommand, buildVisibilityCommand, CANYON_SCENE, canyonCentreLine,
  defaultPosName, parseCanyonSummary, splitArgs,
} from '../js/commands.js';
import { canyonErrors, rms2d, skylineElevation } from '../js/canyon.js';
import {
  l6Service, parseSolution, parseVisibilityCsv, pointSolution, Q, rinexFirstEpoch, rinexObsTimeSpan, runProblems, sniffKind,
} from '../js/formats.js';
import { exportOptionsToml, extraArgsToEntries, importOptionsToml, parseFlatToml } from '../js/options.js';
import {
  convergenceSummary, convergenceTime, ERROR_BINS_M, errorAtElapsed, errorClasses, errorClassLabels, errorSummary, nearestIndex,
  parsePoint, referenceErrors, solutionSummary, toEnu,
} from '../js/analysis.js';
import { addWorkerfsReadAhead } from '../js/engine.js';
import { describeStored } from '../js/store.js';
import { Workspace } from '../js/workspace.js';
import { calendarToGpsSeconds, ecefToLlh, enuFrame, formatGpst, gpsSeconds, llhToEcef } from '../js/geo.js';
import { chooseZoom, enuPlane, TILE_SOURCES, tileCorner, tilesForView, tileUrl, tileXY } from '../js/tiles.js';
import {
  buildCityTrackCommand, buildCityVisibilityCommand, buildPropagationCommands, buildSimulatorCommands, buildSpoofCityCommands, buildSpoofCommands,
  densifyRoute, SKY_NAV, SKY_SPOTS, SPOOF_OFFSETS, SPOOF_TARGETS, spoofSceneAt, spoofSceneInCity, gnssSdrConfig, sigmfMeta,
} from '../js/commands.js';
import {
  direction, errorSeries, localScene, makeCamera, nlosError, routeRun, satellitesFor, stateCounts,
} from '../js/propview.js';
import {
  bestAndWorst, cellIndex, localClock, losClass, parseCityGrid, pdopClass, timeIndexForHour, timeStats, toLatLon, toLocal,
} from '../js/skymap.js';
import { checkImu, readImu } from '../js/imu_check.js';
import { checkInterference, readLog } from '../js/interference.js';
import { clock } from '../js/logcheckview.js';
import { mp4File } from '../js/mp4.js';
import { writtenOver } from '../js/movie.js';
import { positionsOf } from '../js/handoff.js';
import * as search from '../js/attitude_search.js';
import { cellOutlines, coverage, judge, RINGS } from '../js/live_check.js';
import { LiveFlight, quantile } from '../js/live_data.js';
import { rotorShake } from '../js/rotor_shake.js';
import { attitudeAt, CITY_SAMPLE, DRONE_SAMPLE, errorSummary as attitudeErrors, headingChange, imuWarning, kindOf, parseFlight, parseLeft } from '../js/flight_data.js';
import { buildMultiAntennaCommand } from '../js/commands.js';
import { between, bodyAxes, buildDrive, difference, isAttitudeCsv, pairFiles, parseAttitudeCsv } from '../js/attitude_data.js';
import { compareTracks, parseTruthCsv, RTK_COLORS, rtkColor, rtkStats } from '../js/simulatorview.js';
import { roofTriangles } from '../js/prop_city.js';
import { featuredChannel, jammingVerdict, offsetBetween, spectrumOverNoise, spoofVerdict } from '../js/spoofview.js';

const root = new URL('../../', import.meta.url);
const fixture = (path) => readFileSync(new URL(path, root));

// Rows from `gnss solve` / `gnss spp` runs on tests/fixtures/realtime_stress.
const SOLVE_POS = `% LibGNSS++ Position Solution
% GPS_Week GPS_TOW X(m) Y(m) Z(m) Lat(deg) Lon(deg) Height(m) Status NumSat PDOP Ratio Baseline(m) RTKIter RTKObs
2324 187470.000 -3961767.8640 3349009.2099 3698310.1615 35.667552644 139.791093447 40.1859 3 7 2.00 0.0 169.5024 4 24
2324 187470.200 -3961767.9041 3349009.2082 3698310.1877 35.667552681 139.791093748 40.2253 4 7 2.00 12.5 169.4850 2 24
`;
const SPP_POS = `% LibGNSS++ Position Solution
% Format: pos
% Columns: GPS_Week GPS_TOW X(m) Y(m) Z(m) Lat(deg) Lon(deg) Height(m) Status Satellites PDOP Ratio FixedAmbiguities Iterations
2324 187470.000000 -3961773.251602 3349013.914165 3698315.752960 35.667556 139.791092 49.256217 1 7 2.780225 0.000000 0 3
`;
const SOLVE_LLH = `% GPS_Week GPS_TOW Lat(deg) Lon(deg) Height(m) Status
2324 187470.000 35.667552644 139.791093447 40.1859 3
`;

test('geodesy round trip and GPST calendar', () => {
  const xyz = llhToEcef(35.667552644, 139.791093447, 40.1859);
  const llh = ecefToLlh(...xyz);
  assert.ok(Math.abs(llh[0] - 35.667552644) < 1e-9);
  assert.ok(Math.abs(llh[1] - 139.791093447) < 1e-9);
  assert.ok(Math.abs(llh[2] - 40.1859) < 1e-4);
  // 2024-07-23 04:04:30 GPST is week 2324, tow 187470 (fixture header / first epoch).
  assert.equal(calendarToGpsSeconds(2024, 7, 23, 4, 4, 30), gpsSeconds(2324, 187470));
  assert.equal(formatGpst(gpsSeconds(2324, 187470.2), 1), '2024/07/23 04:04:30.2');
});

test('sniffKind recognises RINEX, SP3, receiver logs and solutions', () => {
  const enc = (s) => new TextEncoder().encode(s);
  const obs = '     3.04           OBSERVATION DATA    M: Mixed            RINEX VERSION / TYPE\n';
  const nav = '     3.04           N: GNSS NAV DATA    M: Mixed            RINEX VERSION / TYPE\n';
  const clk = '     3.00           C                   G                   RINEX VERSION / TYPE\n';
  assert.equal(sniffKind('a.rnx', enc(obs)), 'obs');
  assert.equal(sniffKind('a.rnx', enc(nav)), 'nav');
  assert.equal(sniffKind('a.clk', enc(clk)), 'clk');
  assert.equal(sniffKind('x.sp3', enc('#dP2024  7 23  0  0  0.00000000     96 ORBIT IGS20 HLM  IGS\n')), 'sp3');
  assert.equal(sniffKind('rover.rtcm', fixture('tests/fixtures/realtime_stress/rover.rtcm').subarray(0, 64)), 'rtcm');
  assert.equal(sniffKind('log.bin', new Uint8Array([0xb5, 0x62, 1, 7])), 'ubx');
  assert.equal(sniffKind('rtk.pos', enc(SOLVE_POS)), 'pos');
  assert.equal(sniffKind('reference.csv', enc('GPS TOW (s),GPS Week\n')), 'csv');
  assert.equal(sniffKind('demo.obs', fixture('demo/fixtures/synthetic_ppp.obs').subarray(0, 4096)), 'obs');
  assert.equal(sniffKind('demo.sp3', fixture('demo/fixtures/synthetic_ppp.sp3').subarray(0, 4096)), 'sp3');
  assert.equal(sniffKind('demo.clk', fixture('demo/fixtures/synthetic_ppp.clk').subarray(0, 4096)), 'clk');
});

test('rinexObsTimeSpan reads TIME OF FIRST / LAST OBS', () => {
  const header = [
    '  2024     7    23     4     4   30.0000000     GPS         TIME OF FIRST OBS   ',
    '  2024     7    23     4     5   10.0000000     GPS         TIME OF LAST OBS    ',
  ].join('\n');
  const span = rinexObsTimeSpan(header);
  assert.equal(span.first, gpsSeconds(2324, 187470));
  assert.equal(span.last - span.first, 40);
});

test('parseSolution reads libgnss++ pos variants by column name', () => {
  const rtk = parseSolution('rtk.pos', SOLVE_POS);
  assert.equal(rtk.n, 2);
  assert.deepEqual([...rtk.q], [Q.FLOAT, Q.FIX]);
  assert.equal(rtk.ns[0], 7);
  assert.equal(rtk.ratio[1], 12.5);
  assert.equal(rtk.pdop[0], 2.0);
  // Continuous GPST seconds (~1.4e9) keep sub-microsecond resolution.
  assert.ok(Math.abs(rtk.t[1] - rtk.t[0] - 0.2) < 1e-6);

  const spp = parseSolution('spp.pos', SPP_POS);
  assert.equal(spp.q[0], Q.SINGLE);
  assert.ok(Math.abs(spp.x[0] - -3961773.251602) < 1e-6);

  const llh = parseSolution('rtk_llh.pos', SOLVE_LLH);
  assert.equal(llh.q[0], Q.FLOAT);
  const xyz = llhToEcef(35.667552644, 139.791093447, 40.1859);
  assert.ok(Math.abs(llh.x[0] - xyz[0]) < 1e-6);
});

test('parseSolution reads RTKLIB pos and reference CSV fixtures', () => {
  const rtklib = parseSolution('rtklib.pos', fixture('tests/fixtures/rtk/rtklib_rtk_result.pos').toString());
  assert.ok(rtklib.n > 100);
  assert.equal(rtklib.t[0], gpsSeconds(1316, 518400));
  assert.equal(rtklib.q[0], Q.FIX);
  assert.equal(rtklib.ns[0], 7);
  assert.equal(rtklib.ratio[0], 25.0);
  assert.ok(Math.abs(rtklib.lat[0] - 35.132064255) < 1e-12);

  const utc = parseSolution('utc.pos', '%  UTC                   latitude(deg) longitude(deg)  height(m)   Q  ns\n'
    + '2024/07/23 04:04:12.000   35.0 139.0 40.0   5   8\n');
  assert.equal(utc.t[0], gpsSeconds(2324, 187470));

  const ref = parseSolution('reference.csv', fixture('tests/fixtures/realtime_stress/reference.csv').toString());
  assert.ok(ref.n >= 200);
  assert.equal(ref.t[0], gpsSeconds(2324, 187470));
  assert.ok(Math.abs(ref.lat[0] - 35.66755248) < 1e-9);

  assert.throws(() => parseSolution('x.txt', 'hello world\n'), /not a libgnss\+\+/);
});

test('reference errors and statistics', () => {
  const ref = parseSolution('reference.csv', fixture('tests/fixtures/realtime_stress/reference.csv').toString());
  const origin = [ref.lat[0], ref.lon[0], ref.h[0]];
  // The reference against itself has zero error at every epoch.
  const self = referenceErrors(ref, ref, origin);
  const summary = errorSummary(self);
  assert.equal(summary.matched, ref.n);
  assert.ok(summary.horizontalRms < 1e-6 && summary.u.rms < 1e-6);
  // A solution 1 m east of the reference.
  const rtk = parseSolution('rtk.pos', SOLVE_POS);
  const err = referenceErrors(rtk, ref, origin);
  const enuSol = toEnu(rtk, origin);
  assert.ok(Number.isFinite(err.e[0]) && Number.isFinite(enuSol.e[0]));
  const stats = solutionSummary(rtk, enuSol);
  assert.equal(stats.counts.FIX, 1);
  assert.equal(stats.counts.FLOAT, 1);
  assert.equal(stats.fixRate, 0.5);
  assert.equal(nearestIndex(Float64Array.from([1, 2, 3]), 2.4), 1);
});

test('post-processing commands mirror the CLI', () => {
  const rtk = buildPostCommand({
    mode: 'kinematic', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav',
    elevationMask: '15', preset: 'low-cost', iono: 'auto', kml: true, verbose: true,
    extra: '--arfilter --min-ar-sats 6',
  });
  assert.equal(rtk.tool, 'gnss_solve');
  assert.deepEqual(rtk.inputs, ['rover.obs', 'base.obs', 'base.nav']);
  assert.deepEqual(rtk.outputs, ['rover_rtk.pos', 'rover_rtk.kml']);
  assert.deepEqual(rtk.args, [
    '--rover', '/in/rover.obs', '--base', '/in/base.obs', '--nav', '/in/base.nav',
    '--out', '/out/rover_rtk.pos', '--mode', 'kinematic', '--preset', 'low-cost',
    '--elevation-mask-deg', '15', '--kml', '/out/rover_rtk.kml', '--verbose',
    '--arfilter', '--min-ar-sats', '6',
  ]);
  assert.equal(rtk.commandLine,
    'gnss solve --rover rover.obs --base base.obs --nav base.nav --out rover_rtk.pos --mode kinematic '
    + '--preset low-cost --elevation-mask-deg 15 --kml rover_rtk.kml --verbose --arfilter --min-ar-sats 6');

  const ecef = buildPostCommand({
    mode: 'static', rover: 'r.obs', base: 'b.obs', nav: 'n.nav', baseEcef: ['-3961905.0275', '3348993.7526', '3698211.7831'],
  });
  assert.ok(ecef.args.join(' ').includes('--mode static --base-ecef -3961905.0275 3348993.7526 3698211.7831 --no-kml'));

  const spp = buildPostCommand({ mode: 'single', rover: 'r.obs', nav: 'n.nav', maxEpochs: '10', ionoFree: true });
  assert.equal(spp.tool, 'gnss_spp');
  assert.deepEqual(spp.args, [
    '--obs', '/in/r.obs', '--nav', '/in/n.nav', '--out', '/out/r_spp.pos', '--max-epochs', '10',
    '--ionosphere-free', '--summary-json', '/out/r_spp_summary.json',
  ]);

  const ppp = buildPostCommand({
    mode: 'ppp-static', rover: 'synthetic_ppp.obs', sp3: 'synthetic_ppp.sp3', clk: 'synthetic_ppp.clk',
    elevationMask: 10, extra: '--antex igs20.atx', workspaceNames: ['igs20.atx'],
  });
  assert.equal(ppp.tool, 'gnss_ppp');
  assert.deepEqual(ppp.inputs, ['synthetic_ppp.obs', 'synthetic_ppp.sp3', 'synthetic_ppp.clk', 'igs20.atx']);
  assert.ok(ppp.args.includes('--static'));
  assert.deepEqual(ppp.args.slice(-2), ['--antex', '/in/igs20.atx']);
  assert.deepEqual(ppp.args.slice(ppp.args.indexOf('--elevation-mask'), ppp.args.indexOf('--elevation-mask') + 2), ['--elevation-mask', '10']);

  assert.throws(() => buildPostCommand({ mode: 'kinematic', rover: 'r.obs', nav: 'n.nav' }), /needs a base file/);
  assert.throws(() => buildPostCommand({ mode: 'single', rover: 'r.obs', nav: 'n.nav', maxEpochs: '10.5' }),
    /Max epochs must be a whole number >= 0: 10.5/);
  assert.throws(() => buildPostCommand({ mode: 'ppp-static', rover: 'r.obs', sp3: 's.sp3' }), /navigation file or both SP3 and CLK/);
  assert.equal(defaultPosName('run/rover.24o', 'single'), 'run/rover_spp.pos');
});

test('convert and rinex-info commands', () => {
  const rtcm = buildConvertCommand({
    input: 'base.rtcm', format: 'rtcm', gpsWeek: 2324, obsOut: 'base.obs', navOut: 'base.nav', quiet: true,
  });
  assert.equal(rtcm.commandLine,
    'gnss convert --input base.rtcm --format rtcm --gps-week 2324 --obs-out base.obs --nav-out base.nav --quiet');
  const ubx = buildConvertCommand({ input: 'log.ubx', format: 'ubx', gpsWeek: 2324, obsOut: 'log.obs', navOut: 'log.nav' });
  assert.deepEqual(ubx.args, ['--input', '/in/log.ubx', '--format', 'ubx', '--obs-out', '/out/log.obs', '--nav-rinex-out', '/out/log.nav']);
  assert.throws(() => buildConvertCommand({ input: 'x.rtcm', format: 'rtcm' }), /at least one RINEX output/);
  assert.throws(() => buildConvertCommand({ input: 'x.rtcm', format: 'rtcm', gpsWeek: '2324.5', obsOut: 'x.obs' }),
    /GPS week must be a whole number >= 0: 2324.5/);
  assert.throws(() => buildConvertCommand({ input: 'x.rtcm', format: 'rtcm', limit: '-3', obsOut: 'x.obs' }),
    /Limit must be a whole number >= 0: -3/);

  const info = buildInfoCommand({ files: ['rover.obs', 'base.nav'], countRecords: true });
  assert.deepEqual(info.args, ['--count-records', '/in/rover.obs', '/in/base.nav']);
  assert.equal(info.commandLine, 'gnss rinex-info --count-records rover.obs base.nav');
});

test('splitArgs handles quotes and escapes', () => {
  assert.deepEqual(splitArgs(` --a 1  --b "two words" 'x y' c\\ d ""`), ['--a', '1', '--b', 'two words', 'x y', 'c d', '']);
  assert.deepEqual(splitArgs(''), []);
  assert.throws(() => splitArgs('"open'), /unterminated/);
});

test('options TOML export matches the CLI --config schema and round-trips', () => {
  const opts = {
    mode: 'static', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', preset: 'survey', iono: 'iflc',
    ratio: '2.5', elevationMask: '15', maxEpochs: '', kml: false, verbose: true,
    baseEcef: ['-3961905.0275', '3348993.7526', '3698211.7831'],
    extra: '--arfilter --min-ar-sats 6 --no-glonass --rtk-snr-reference-dbhz 42',
  };
  const toml = exportOptionsToml(opts, 'gnss solve ...');
  const { sections } = parseFlatToml(toml);
  assert.deepEqual(sections.gnss_solve, [
    ['mode', 'static'], ['preset', 'survey'], ['iono', 'iflc'], ['ratio', '2.5'], ['elevation_mask_deg', '15'],
    ['base_ecef', ['-3961905.0275', '3348993.7526', '3698211.7831']], ['kml', false], ['verbose', true],
    ['arfilter', true], ['min_ar_sats', '6'], ['no_glonass', true], ['rtk_snr_reference_dbhz', '42'],
  ]);
  assert.match(toml, /^base_ecef = \[-3961905\.0275, 3348993\.7526, 3698211\.7831\]$/m);
  assert.match(toml, /^preset = "survey"$/m);
  assert.doesNotMatch(toml, /rover|base\.obs/); // input/output files are not written

  const back = importOptionsToml(toml);
  assert.equal(back.mode, 'static');
  assert.deepEqual(back.fields, {
    kml: false, verbose: true, enableAr: false, realtime: false, combined: false, basePos: 'ecef', preset: 'survey', iono: 'iflc', ratio: '2.5',
    elevationMask: '15', baseX: '-3961905.0275', baseY: '3348993.7526', baseZ: '3698211.7831',
  });
  assert.equal(back.extra, '--arfilter --min-ar-sats 6 --no-glonass --rtk-snr-reference-dbhz 42');

  const ppp = exportOptionsToml({ mode: 'ppp-kinematic', elevationMask: 10, enableAr: true, extra: '' });
  assert.deepEqual(parseFlatToml(ppp).sections.gnss_ppp, [['kinematic', true], ['elevation_mask', '10'], ['enable_ar', true]]);
  assert.equal(importOptionsToml(ppp).mode, 'ppp-kinematic');
  assert.throws(() => exportOptionsToml({ mode: 'single' }), /gnss spp has no --config/);
  assert.throws(() => extraArgsToEntries('stray --x'), /does not follow an --option/);
});

test('Real-time equivalent checkbox: --realtime and its TOML key', () => {
  const rtk = buildPostCommand({ mode: 'kinematic', rover: 'r.obs', base: 'b.obs', nav: 'b.nav', realtime: true });
  assert.ok(rtk.args.includes('--realtime'), rtk.commandLine);
  const spp = buildPostCommand({ mode: 'single', rover: 'r.obs', nav: 'b.nav', realtime: true });
  assert.ok(spp.args.includes('--realtime'), spp.commandLine);
  const ppp = buildPostCommand({
    mode: 'ppp-static', rover: 'r.obs', nav: 'b.nav', corrections: 'has-idd', hasIdd: 'idd.rtc', realtime: true,
  });
  assert.ok(ppp.args.includes('--realtime'), ppp.commandLine);
  assert.ok(!buildPostCommand({ mode: 'kinematic', rover: 'r.obs', base: 'b.obs', nav: 'b.nav' }).args.includes('--realtime'));
  // Final orbit / clock products are post-processed; batch FGO and RTK + IMU have no such mode.
  assert.throws(() => buildPostCommand({ mode: 'ppp-static', rover: 'r.obs', nav: 'b.nav', sp3: 'x.sp3', clk: 'x.clk', realtime: true }),
    /cannot use SP3/);
  assert.throws(() => buildPostCommand({ mode: 'fgo', rover: 'r.obs', base: 'b.obs', nav: 'b.nav', realtime: true }),
    /no real-time equivalent mode/);

  for (const mode of ['kinematic', 'ppp-kinematic']) {
    const toml = exportOptionsToml({ mode, realtime: true, kml: true, extra: '' });
    assert.match(toml, /^realtime = true$/m);
    const back = importOptionsToml(toml);
    assert.equal(back.mode, mode);
    assert.equal(back.fields.realtime, true);
    assert.equal(back.extra, '');
  }
  assert.equal(importOptionsToml(exportOptionsToml({ mode: 'kinematic', kml: true, extra: '' })).fields.realtime, false);
});

test('Forward + backward checkbox: --combined (RTK, PPP) and its TOML key', () => {
  const rtk = buildPostCommand({ mode: 'kinematic', rover: 'r.obs', base: 'b.obs', nav: 'b.nav', combined: true });
  assert.ok(rtk.args.includes('--combined'), rtk.commandLine);
  assert.ok(!buildPostCommand({ mode: 'kinematic', rover: 'r.obs', base: 'b.obs', nav: 'b.nav' }).args.includes('--combined'));
  assert.throws(() => buildPostCommand({ mode: 'single', rover: 'r.obs', nav: 'b.nav', combined: true }),
    /no forward \+ backward mode/);
  const ppp = buildPostCommand({
    mode: 'ppp-kinematic', rover: 'r.obs', nav: 'b.nav', corrections: 'has-sis', hasPages: 'p.txt', combined: true,
  });
  assert.ok(ppp.args.includes('--combined'), ppp.commandLine);
  assert.throws(() => buildPostCommand({
    mode: 'ppp-static', rover: 'r.obs', nav: 'b.nav', corrections: 'clas', clasL6: 'x.l6', combined: true,
  }), /CLAS has no forward \+ backward mode/);
  assert.throws(() => buildPostCommand({
    mode: 'kinematic', rover: 'r.obs', base: 'b.obs', nav: 'b.nav', combined: true, realtime: true,
  }), /cannot be real-time equivalent/);

  for (const mode of ['kinematic', 'ppp-kinematic']) {
    const toml = exportOptionsToml({ mode, combined: true, kml: true, extra: '' });
    assert.match(toml, /^combined = true$/m);
    const back = importOptionsToml(toml);
    assert.equal(back.mode, mode);
    assert.equal(back.fields.combined, true);
    assert.equal(back.extra, '');
  }
  assert.equal(importOptionsToml(exportOptionsToml({ mode: 'kinematic', kml: true, extra: '' })).fields.combined, false);
});

test('options import reads the repository example configs', () => {
  const solve = importOptionsToml(fixture('configs/examples/solve.example.toml').toString());
  assert.equal(solve.mode, 'kinematic');
  assert.equal(solve.fields.preset, 'low-cost');
  assert.equal(solve.fields.ratio, '2.4');
  assert.equal(solve.fields.maxEpochs, '0');
  assert.deepEqual(solve.files, { data_dir: 'run1', nav: 'base.nav', out: 'rtk_solution.pos' });
  assert.equal(solve.extra, '--max-subset-ar-drop-steps 18 --rtk-snr-weighting --no-arfilter');

  const ppp = importOptionsToml(fixture('configs/examples/ppp_static.toml').toString());
  assert.equal(ppp.mode, 'ppp-static');
  assert.equal(ppp.fields.enableAr, true);
  assert.equal(ppp.fields.ratio, '3.0');
  assert.equal(ppp.fields.pppCorr, 'products');
  assert.equal(ppp.extra, '--estimate-troposphere');

  const odd = importOptionsToml('[gnss_solve]\nmode = "auto"\nratio = "sat-count"\npreset = "unknown"\n');
  assert.equal(odd.mode, 'kinematic');
  assert.deepEqual(odd.notes, ['mode = "auto" has no GUI equivalent; using kinematic']);
  assert.equal(odd.extra, '--ratio sat-count --preset unknown');
});

test('WORKERFS read-ahead returns the same bytes with far fewer blob reads', () => {
  // Stand-ins for Emscripten's WORKERFS: Blob-backed nodes read with a
  // synchronous FileReader (FileReaderSync exists only in browser workers).
  class BytesBlob extends Blob {
    constructor(bytes) { super([bytes]); this.bytes = bytes; }
    slice(start, end) { return new BytesBlob(this.bytes.subarray(start, end)); }
  }
  const data = new Uint8Array(1_000_003).map((_, i) => (i * 7919) % 251);
  const blob = new BytesBlob(data);
  let reads = 0;
  const workerfs = {
    reader: { readAsArrayBuffer(b) { reads += 1; return b.bytes.slice().buffer; } },
    stream_ops: {
      read(stream, buffer, offset, length, position) {
        if (position >= stream.node.size) return 0;
        const chunk = stream.node.contents.slice(position, position + length);
        buffer.set(new Uint8Array(workerfs.reader.readAsArrayBuffer(chunk)), offset);
        return chunk.size;
      },
    },
  };
  const stream = { node: { contents: blob, size: data.length } };
  assert.ok(addWorkerfsReadAhead(workerfs, 65536));
  assert.equal(addWorkerfsReadAhead(workerfs, 65536), false); // patched once
  // Sequential 4 KiB reads, a seek back, an unaligned tail and a large read.
  const out = new Uint8Array(data.length + 16);
  let pos = 0;
  while (pos < data.length) {
    const n = workerfs.stream_ops.read(stream, out, pos, 4096, pos);
    assert.ok(n > 0);
    pos += n;
  }
  assert.deepEqual(out.subarray(0, data.length), data);
  assert.equal(workerfs.stream_ops.read(stream, out, 0, 10, data.length), 0);
  const seek = new Uint8Array(300);
  assert.equal(workerfs.stream_ops.read(stream, seek, 0, 300, 12345), 300);
  assert.deepEqual(seek, data.subarray(12345, 12645));
  assert.equal(workerfs.stream_ops.read(stream, seek, 0, 300, data.length - 7), 7);
  assert.deepEqual(seek.subarray(0, 7), data.subarray(data.length - 7));
  const big = new Uint8Array(200_000);
  assert.equal(workerfs.stream_ops.read(stream, big, 0, big.length, 5), big.length);
  assert.deepEqual(big, data.subarray(5, 200_005));
  // ~1 MB in 4 KiB reads: 16 chunk reads instead of ~245.
  assert.ok(reads < 25, `blob reads: ${reads}`);
});

// Rows from `gnss visibility` on the converted realtime_stress rover file.
const VIS_CSV = `epoch_index,week,tow,satellite,system,signal,azimuth_deg,elevation_deg,snr_dbhz,has_pseudorange,has_carrier_phase,has_doppler,lli
1,2324,187470.000,G05,GPS,GPS_L1CA,293.612610,39.445566,41.500000,1,1,1,0
1,2324,187470.000,E11,Galileo,GAL_E1,125.958785,44.705874,38.375000,1,1,1,0
1,2324,187470.000,G13,GPS,GPS_L1CA,80.1,20.2,,1,0,1,0
2,2324,187470.200,G05,GPS,GPS_L1CA,293.613000,39.445000,41.250000,1,1,1,1
`;

test('visibility CSV: sniffing, parsing and satellite order', () => {
  assert.equal(sniffKind('rover_vis.csv', new TextEncoder().encode(VIS_CSV)), 'vis');
  const vis = parseVisibilityCsv('rover_vis.csv', VIS_CSV);
  assert.equal(vis.n, 4);
  assert.deepEqual(vis.sats, ['G05', 'G13', 'E11']); // GPS before Galileo, PRN order
  assert.deepEqual([...vis.sat], [0, 2, 1, 0]);
  assert.deepEqual([...vis.sys], [0, 2, 0, 0]);
  assert.deepEqual([...vis.lli], [0, 0, 0, 1]);
  assert.ok(Number.isNaN(vis.snr[2]));
  assert.equal(vis.epochs.length, 2);
  assert.equal(vis.t[0], gpsSeconds(2324, 187470));
  assert.ok(vis.hasLli);
  // Older CSVs without the lli column still parse.
  const legacy = VIS_CSV.replace(/,lli\n/, '\n').replace(/,(0|1)\n/g, '\n');
  assert.equal(parseVisibilityCsv('old.csv', legacy).hasLli, false);
  assert.throws(() => parseVisibilityCsv('x.csv', 'a,b\n1,2\n'), /not a gnss visibility CSV/);
});

test('visibility command', () => {
  const vis = buildVisibilityCommand({ obs: 'rover.obs', nav: 'base.nav', minElevation: '10' });
  assert.equal(vis.commandLine,
    'gnss visibility --obs rover.obs --nav base.nav --csv rover_vis.csv --summary-json rover_vis_summary.json '
    + '--min-elevation-deg 10 --quiet');
  assert.deepEqual(vis.outputs, ['rover_vis.csv', 'rover_vis_summary.json']);
  const ecef = buildVisibilityCommand({ obs: 'r.obs', nav: 'n.nav', receiverEcef: ['-3961767.63', '3349008.712', '3698309.78'] });
  assert.ok(ecef.args.join(' ').includes('--receiver-ecef -3961767.63 3349008.712 3698309.78'));
  assert.throws(() => buildVisibilityCommand({ obs: 'r.obs' }), /navigation file/);
});

test('RTK + IMU command, IMU sniffing and options round trip', () => {
  const imuHead = 'GPS TOW (s), GPS Week, Acc X (m/s^2), Acc Y (m/s^2), Acc Z (m/s^2), Ang Rate X (deg/s),  Ang Rate Y (deg/s),  Ang Rate Z (deg/s)\n';
  assert.equal(sniffKind('imu.csv', new TextEncoder().encode(imuHead)), 'imu');
  assert.equal(sniffKind('imu.csv', fixture('tests/fixtures/realtime_stress/imu.csv').subarray(0, 4096)), 'imu');
  // The reference trajectory (attitude and velocity, no accelerations) stays a reference CSV.
  assert.equal(sniffKind('reference.csv', fixture('tests/fixtures/realtime_stress/reference.csv').subarray(0, 4096)), 'csv');

  const opts = {
    mode: 'rtk-imu', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', imu: 'imu.csv',
    leverArm: ['0.31', '0', '0.55'], tightCoupling: true, imuFormat: 'ppc', preset: 'low-cost', ratio: '2.4', kml: false,
  };
  const cmd = buildPostCommand(opts);
  assert.equal(cmd.tool, 'gnss_fuse');
  assert.deepEqual(cmd.inputs, ['rover.obs', 'base.obs', 'base.nav', 'imu.csv']);
  assert.deepEqual(cmd.outputs, ['rover_fused.pos', 'rover_fused_rtk.pos']);
  assert.equal(cmd.commandLine,
    'gnss fuse --rover rover.obs --base base.obs --nav base.nav --imu imu.csv --out rover_fused.pos '
    + '--rtk-pos-out rover_fused_rtk.pos --lever-arm 0.31,0,0.55 --navi776-tc --preset low-cost --ratio 2.4');
  assert.throws(() => buildPostCommand({ ...opts, imu: '' }), /needs an IMU \(CSV\) file/);
  const loose = buildPostCommand({ ...opts, leverArm: ['', '', ''], tightCoupling: false, imuFormat: 'rtklibexplorer-sf', kml: true });
  assert.ok(loose.args.includes('--imu-format') && !loose.args.includes('--lever-arm') && !loose.args.includes('--navi776-tc'));
  assert.deepEqual(loose.outputs, ['rover_fused.pos', 'rover_fused_rtk.pos', 'rover_fused.kml']);
  assert.ok(loose.commandLine.endsWith('--kml rover_fused.kml'));

  const toml = exportOptionsToml(opts);
  assert.match(toml, /^\[gnss_fuse\]$/m);
  assert.deepEqual(parseFlatToml(toml).sections.gnss_fuse, [
    ['lever_arm', ['0.31', '0', '0.55']], ['navi776_tc', true], ['preset', 'low-cost'], ['ratio', '2.4'],
  ]);
  assert.match(toml, /# Use: gnss fuse --config/);
  const back = importOptionsToml(toml);
  assert.equal(back.mode, 'rtk-imu');
  assert.equal(back.tool, 'gnss_fuse');
  assert.deepEqual([back.fields.leverX, back.fields.leverY, back.fields.leverZ], ['0.31', '0', '0.55']);
  assert.equal(back.fields.tightCoupling, true);
  assert.equal(back.fields.preset, 'low-cost');
  assert.equal(back.extra, '');
  const fromCli = importOptionsToml('[gnss_fuse]\nimu = "data/run1/imu.csv"\nlever_arm = "0.5,0,1"\nimu_format = "rtklibexplorer-sf"\nzupt = true\n');
  assert.deepEqual(fromCli.files, { imu: 'imu.csv' });
  assert.deepEqual([fromCli.fields.leverX, fromCli.fields.leverY, fromCli.fields.leverZ], ['0.5', '0', '1']);
  assert.equal(fromCli.fields.imuFormat, 'rtklibexplorer-sf');
  assert.equal(fromCli.fields.tightCoupling, false);
  assert.equal(fromCli.extra, '--zupt');
});

test('map tiles: ENU placement, tile choice and coverage', () => {
  const origin = [35.667552644, 139.791093447, 40.19];
  const plane = enuPlane(origin);
  const near = (a, b, tol) => assert.ok(Math.abs(a - b) < tol, `${a} vs ${b}`);
  const [e0, n0] = plane.toEnu(origin[0], origin[1]);
  near(e0, 0, 1e-6); near(n0, 0, 1e-6);
  // toLatLon() takes the tangent-plane point, which rises above the origin
  // height by d^2 / 2R (57 m at 27 km); that is all the round trip loses.
  for (const [e, n, tol] of [[1234.5, -678.9, 0.01], [-15000, 22000, 0.5]]) {
    const [lat, lon] = plane.toLatLon(e, n);
    const [e2, n2] = plane.toEnu(lat, lon);
    near(e2, e, tol); near(n2, n, tol);
  }
  // Tile corners land where toEnu() of the solution points does.
  const sol = parseSolution('t.pos', `% GPS_Week GPS_TOW Lat(deg) Lon(deg) Height(m) Status
2324 0.0 ${origin[0] + 0.009} ${origin[1] + 0.011} ${origin[2]} 1
`);
  const enu = toEnu(sol, origin);
  const [pe, pn] = plane.toEnu(sol.lat[0], sol.lon[0]);
  near(pe, enu.e[0], 1e-6); near(pn, enu.n[0], 1e-6);

  // The tile under a point matches the standard slippy-map formula.
  const z = 16;
  const n = 2 ** z;
  const rad = (origin[0] * Math.PI) / 180;
  const expectX = Math.floor(((origin[1] + 180) / 360) * n);
  const expectY = Math.floor(((1 - Math.log(Math.tan(rad) + 1 / Math.cos(rad)) / Math.PI) / 2) * n);
  const [one] = tilesForView({ x0: -1, x1: 1, y0: -1, y1: 1 }, plane, z);
  assert.deepEqual([one.z, one.x, one.y], [z, expectX, expectY]);
  assert.ok(one.x0 <= 0 && one.x1 >= 0 && one.y0 <= 0 && one.y1 >= 0);
  const [cLat, cLon] = tileCorner(expectX, expectY, z);
  const [fx, fy] = tileXY(cLat, cLon, z);
  near(fx, expectX, 1e-6); near(fy, expectY, 1e-6);
  assert.equal(tileUrl(TILE_SOURCES.osm, one.z, one.x, one.y), `https://tile.openstreetmap.org/16/${expectX}/${expectY}.png`);
  assert.equal(tileUrl(TILE_SOURCES['gsi-photo'], 16, 1, 2), 'https://cyberjapandata.gsi.go.jp/xyz/seamlessphoto/16/1/2.jpg');

  // A view is covered. Neighbouring tiles meet to within the curvature of
  // meridians / parallels across one tile in the ENU plane: under 0.1 m here,
  // where a 600 px plot shows ~2.7 m per pixel.
  const view = { x0: -900, x1: 700, y0: -400, y1: 650 };
  const tiles = tilesForView(view, plane, 15);
  assert.ok(tiles.length > 1);
  assert.ok(Math.min(...tiles.map((t) => t.x0)) <= view.x0 && Math.max(...tiles.map((t) => t.x1)) >= view.x1);
  assert.ok(Math.min(...tiles.map((t) => t.y0)) <= view.y0 && Math.max(...tiles.map((t) => t.y1)) >= view.y1);
  for (const a of tiles) {
    const right = tiles.find((b) => b.y === a.y && b.x === a.x + 1);
    if (right) near(right.x0, a.x1, 0.1);
    const below = tiles.find((b) => b.x === a.x && b.y === a.y + 1);
    if (below) near(below.y1, a.y0, 0.1);
  }
  assert.deepEqual(tilesForView({ x0: -1e5, x1: 1e5, y0: -1e5, y1: 1e5 }, plane, 18), [], 'too many tiles');

  // One tile pixel per screen pixel: ~1.94 m/px is zoom 16 at Tokyo; clamped to the source range.
  const res16 = (156543.03392 * Math.cos(rad)) / 2 ** 16;
  assert.equal(chooseZoom(res16, origin[0], 19), 16);
  assert.equal(chooseZoom(res16 / 2, origin[0], 19), 17);
  assert.equal(chooseZoom(res16 / 2, origin[0], 19, 2), 18);
  assert.equal(chooseZoom(0.001, origin[0], TILE_SOURCES['gsi-std'].maxZoom), 18);
  assert.equal(chooseZoom(1e7, origin[0], 19), 0);
});

test('workspace keeps a restored file\'s time stamp; stored-files summary', async () => {
  const ws = new Workspace();
  const events = [];
  ws.addEventListener('change', (e) => events.push(e.detail));
  const restored = await ws.add('rover.obs', new Blob(['     3.04           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n']), 'sample', { added: 1234 });
  assert.equal(restored.added, 1234);
  assert.equal(restored.kind, 'obs');
  const fresh = await ws.add('later.pos', '% x\n', 'output');
  assert.ok(fresh.added > 1234);
  assert.deepEqual(ws.list().map((f) => f.name), ['later.pos', 'rover.obs']);
  ws.remove('rover.obs');
  ws.clear();
  assert.deepEqual(events, [{ added: 'rover.obs' }, { added: 'later.pos' }, { removed: 'rover.obs' }, {}]);

  const blob = (n) => ({ blob: { size: n } });
  assert.equal(describeStored([]), '0 files, 0 kB');
  assert.equal(describeStored([blob(1500)]), '1 file, 2 kB');
  assert.equal(describeStored([blob(90e6), blob(36e6)]), '2 files, 126.0 MB');
  assert.equal(describeStored([blob(2.5e9)]), '1 file, 2.50 GB');
});

test('horizontal error classes for colouring a track', () => {
  const err = {
    e: Float64Array.from([0.03, 0.2, 0.6, -2, 30, NaN, 0.1]),
    n: Float64Array.from([0.04, 0, 0, 0, 0, NaN, 0]),
  };
  // 0.05 m, 0.2, 0.6, 2, 30, unmatched, exactly on the 0.1 m edge (goes up).
  assert.deepEqual([...errorClasses(err)], [0, 1, 2, 3, 4, 5, 1]);
  assert.deepEqual(errorClassLabels(), ['< 0.1 m', '0.1–0.3 m', '0.3–1 m', '1–3 m', '≥ 3 m', 'no reference']);
  assert.equal(errorClassLabels().length, ERROR_BINS_M.length + 2);
  assert.deepEqual([...errorClasses({ e: [0.5], n: [0] }, [1])], [0]);
});

test('FGO command and options', () => {
  const opts = {
    mode: 'fgo', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', fgoPreset: 'real-data-fixed',
    ratio: '2.5', elevationMask: '15', maxEpochs: '400', kml: true, verbose: true, baseEcef: null,
  };
  const cmd = buildPostCommand(opts);
  assert.equal(cmd.tool, 'gnss_fgo');
  assert.deepEqual(cmd.inputs, ['rover.obs', 'base.obs', 'base.nav']);
  assert.deepEqual(cmd.outputs, ['rover_fgo.pos', 'rover_fgo_summary.json']);
  assert.equal(cmd.commandLine,
    'gnss fgo --obs rover.obs --base base.obs --nav base.nav --out rover_fgo.pos --preset real-data-fixed '
    + '--epoch-lambda-fixed-output --report-batch-fix-as-float '
    + '--lambda-ratio-threshold 2.5 --min-elevation 15 --max-epochs 400 --summary-json rover_fgo_summary.json');
  assert.equal(defaultPosName('rover.obs', 'fgo'), 'rover_fgo.pos');
  const plain = buildPostCommand({ mode: 'fgo', rover: 'r.obs', base: 'b.obs', nav: 'n.nav' });
  assert.ok(plain.args.join(' ').includes('--preset real-data-float'), 'float preset by default');
  assert.ok(!plain.args.includes('--epoch-lambda-fixed-output'), 'no AR flags for the float preset');
  assert.throws(() => buildPostCommand({ ...opts, base: '' }), /needs a base file/);
  assert.throws(() => exportOptionsToml(opts), /gnss fgo has no --config/);
});

test('rinexFirstEpoch reads OBS / NAV first epochs (RINEX 2 and 3)', () => {
  const header = (type) => `     3.04           ${type.padEnd(20)}M                   RINEX VERSION / TYPE\n`
    + '                                                            END OF HEADER\n';
  const at = (...ymdhms) => calendarToGpsSeconds(...ymdhms);
  assert.equal(rinexFirstEpoch(fixture('demo/fixtures/synthetic_ppp.obs').toString()), at(2026, 3, 26, 1, 0, 0));
  assert.equal(rinexFirstEpoch(`${header('NAVIGATION DATA')}G04 2024  7 23  4  0  0 4.093437455595D-04 7.73D-12 0.0D+00\n`),
    at(2024, 7, 23, 4, 0, 0));
  assert.equal(rinexFirstEpoch(`${header('OBSERVATION DATA')}> 2024 07 23 04 04 30.0000000  0 10\n`), at(2024, 7, 23, 4, 4, 30));
  // RINEX 2 NAV (PRN, 2-digit year) and OBS epoch lines.
  assert.equal(rinexFirstEpoch(`${header('N: GPS NAV DATA')} 4 24  7 23  4  0  0.0 4.093437455595D-04 7.7D-12 0.0D+00\n`),
    at(2024, 7, 23, 4, 0, 0));
  assert.equal(rinexFirstEpoch(`${header('OBSERVATION DATA')} 05  4  2  0  0  0.0000000  0  8G01G02\n`), at(2005, 4, 2, 0, 0, 0));
  // TIME OF FIRST OBS wins; no header end or no epoch gives null.
  const withFirst = '  2024     7    23     4     4   30.0000000     GPS         TIME OF FIRST OBS\n';
  assert.equal(rinexFirstEpoch(`${withFirst}${header('OBSERVATION DATA')}> 2030 01 01 00 00 00.0  0  1\n`), at(2024, 7, 23, 4, 4, 30));
  assert.equal(rinexFirstEpoch('no header here'), null);
  assert.equal(rinexFirstEpoch(`${header('NAVIGATION DATA')}     6.800000000000D+01-1.349687500000D+02\n`), null);
});

// Raw QZSS L6 frames: preamble, PRN, message type ID (vendor / facility /
// correction service / ... bits), then the data part (zeros here).
function l6Frames(...headers) {
  const out = new Uint8Array(250 * headers.length);
  headers.forEach(([prn, type], i) => out.set([0x1a, 0xcf, 0xfc, 0x1d, prn, type], 250 * i));
  return out;
}

test('code biases (Bias-SINEX) go with SP3 / CLK products', () => {
  const header = '%=BIA 1.00 COD 2022:331:13573 IGS 2022:328:00000 2022:329:00000 A 00006641\n';
  assert.equal(sniffKind('biases.txt', new TextEncoder().encode(header)), 'bia');
  assert.equal(sniffKind('com22374.bia', new Uint8Array()), 'bia');
  assert.equal(sniffKind('CAS0MGXRAP_20223280000_01D_01D_DCB.BSX', new Uint8Array()), 'bia');

  const common = { mode: 'ppp-static', rover: 'obe4.obs', nav: 'brdc.rnx' };
  const withBiases = buildPostCommand({
    ...common, sp3: 'com22374.eph', clk: 'com22374.clk', antex: 'igs14.atx', dcb: 'com22374.bia',
  });
  assert.match(
    withBiases.commandLine,
    /^gnss ppp --obs obe4\.obs --nav brdc\.rnx --sp3 com22374\.eph --clk com22374\.clk --dcb com22374\.bia --antex igs14\.atx --out obe4_ppp\.pos --static/);
  assert.ok(withBiases.inputs.includes('com22374.bia'));
  assert.deepEqual(
    withBiases.args.slice(withBiases.args.indexOf('--dcb'), withBiases.args.indexOf('--dcb') + 2),
    ['--dcb', '/in/com22374.bia']);

  // Without the precise clocks the biases have nothing to refer to.
  assert.throws(
    () => buildPostCommand({ ...common, dcb: 'com22374.bia' }),
    /Code biases \(--dcb\) need SP3 and CLK products/);
  // Not passed with SSR corrections, which carry their own code biases.
  const hasIdd = buildPostCommand({
    ...common, corrections: 'has-idd', hasIdd: 'idd.rtc', dcb: 'com22374.bia',
  });
  assert.ok(!hasIdd.args.includes('--dcb'));
});

test('QZSS L6 logs and ANTEX files are recognised', () => {
  // Header bytes as in the MADOCALIB / CLASLIB sample logs.
  assert.equal(l6Service(l6Frames([204, 0x41], [204, 0x61], [204, 0x40])), 'l6e');
  assert.equal(l6Service(l6Frames([201, 0x45], [201, 0x44])), 'l6d');
  assert.equal(l6Service(l6Frames([193, 0xa1], [193, 0xa0])), 'clas');
  assert.equal(l6Service(l6Frames([199, 0x61])), 'l6');
  assert.equal(l6Service(new Uint8Array([0x1a, 0xcf, 0xfc])), null);
  assert.equal(l6Service(new TextEncoder().encode('     3.04           OBSERVATION DATA')), null);
  assert.equal(sniffKind('2025091A.204.l6', l6Frames([204, 0x40])), 'l6e');
  assert.equal(sniffKind('2025091A.200.l6', l6Frames([200, 0x45])), 'l6d');
  assert.equal(sniffKind('2019239Q.l6', l6Frames([193, 0xa0])), 'clas');
  assert.equal(sniffKind('capture.bin', l6Frames([193, 0xb1])), 'clas');
  assert.equal(sniffKind('empty.l6', new Uint8Array()), 'l6');
  const antex = '     1.4            M                                       ANTEX VERSION / SYST\n';
  assert.equal(sniffKind('igs20.txt', new TextEncoder().encode(antex)), 'atx');
  assert.equal(sniffKind('igs20.atx', new Uint8Array()), 'atx');
});

test('MADOCA-PPP and CLAS commands mirror gnss ppp', () => {
  const common = { mode: 'ppp-kinematic', rover: 'MIZU.rnx', nav: 'BRDM.rnx', kml: false };
  const madoca = buildPostCommand({
    ...common, corrections: 'madoca', l6e: ['2025091A.204.l6', '2025091A.206.l6'],
    l6d: ['2025091A.200.l6', '2025091A.201.l6'], antex: 'igs20.atx', enableAr: true, maxEpochs: '120',
    sp3: 'ignored.sp3',
  });
  assert.equal(madoca.tool, 'gnss_ppp');
  assert.equal(madoca.commandLine,
    'gnss ppp --obs MIZU.rnx --nav BRDM.rnx --madoca-l6 2025091A.204.l6 --madoca-l6 2025091A.206.l6 '
    + '--madoca-l6d 2025091A.200.l6 --madoca-l6d 2025091A.201.l6 --antex igs20.atx --out MIZU_madoca.pos '
    + '--kinematic --max-epochs 120 --ar-method per-freq --enable-ar --ar-ratio-threshold 1.5 '
    + '--convergence-policy local-enu --convergence-threshold-horizontal 0.75 --convergence-threshold-vertical 1.25 '
    + '--summary-json MIZU_madoca_summary.json');
  assert.deepEqual(madoca.inputs, [
    'MIZU.rnx', 'BRDM.rnx', '2025091A.204.l6', '2025091A.206.l6', '2025091A.200.l6', '2025091A.201.l6', 'igs20.atx',
  ]);
  // L6D needs the per-frequency filter even without AR; L6E alone needs neither.
  const float = buildPostCommand({ ...common, corrections: 'madoca', l6e: ['e.l6'], l6d: ['d.l6'], ratio: '2' });
  assert.match(float.commandLine, /--madoca-l6d d\.l6 --out MIZU_madoca\.pos --kinematic --ar-method per-freq --summary-json/);
  const l6eOnly = buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'madoca', l6e: ['e.l6'] });
  assert.doesNotMatch(l6eOnly.commandLine, /--ar-method|--enable-ar/);
  assert.match(l6eOnly.commandLine, /--static/);
  assert.match(buildPostCommand({ ...common, corrections: 'madoca', l6e: ['e.l6'], enableAr: true, ratio: '2' }).commandLine,
    /--enable-ar --ar-ratio-threshold 2 --convergence-policy/);

  const clas = buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'clas', clasL6: '2019239Q.l6', enableAr: true });
  assert.equal(clas.commandLine,
    'gnss ppp --obs MIZU.rnx --nav BRDM.rnx --ssr 2019239Q.l6 --clas-osr --out MIZU_clas.pos --static '
    + '--summary-json MIZU_clas_summary.json');

  const products = buildPostCommand({ mode: 'ppp-static', rover: 'r.obs', nav: 'n.nav', enableAr: true, ratio: '2.5', l6e: ['e.l6'] });
  assert.match(products.commandLine, /--static --enable-ar --ar-ratio-threshold 2\.5 --summary-json r_ppp_summary\.json$/);
  assert.doesNotMatch(products.commandLine, /madoca/);

  assert.throws(() => buildPostCommand({ ...common, nav: '', corrections: 'madoca', l6e: ['e.l6'] }), /MADOCA-PPP needs a navigation file/);
  assert.throws(() => buildPostCommand({ ...common, corrections: 'madoca', l6e: [] }), /at least one L6E file/);
  assert.throws(() => buildPostCommand({ ...common, corrections: 'clas' }), /CLAS needs an L6 file/);
  assert.throws(() => buildPostCommand({ ...common, corrections: 'ssr' }), /unknown PPP corrections/);
  assert.equal(defaultPosName('MIZU.rnx', 'ppp-static', 'madoca'), 'MIZU_madoca.pos');
  assert.equal(defaultPosName('MIZU.rnx', 'kinematic', 'madoca'), 'MIZU_rtk.pos');
});

test('MADOCA-PPP and CLAS options round-trip through TOML', () => {
  const madoca = exportOptionsToml({
    mode: 'ppp-kinematic', corrections: 'madoca', l6e: ['e.l6'], l6d: ['d.l6'], enableAr: true, elevationMask: '10', extra: '',
  });
  assert.deepEqual(parseFlatToml(madoca).sections.gnss_ppp, [
    ['kinematic', true], ['elevation_mask', '10'], ['ar_method', 'per-freq'], ['enable_ar', true],
    ['ar_ratio_threshold', '1.5'], ['convergence_policy', 'local-enu'],
    ['convergence_threshold_horizontal', '0.75'], ['convergence_threshold_vertical', '1.25'],
  ]);
  assert.doesNotMatch(madoca, /\.l6/); // correction logs are inputs, not options
  const back = importOptionsToml(madoca);
  assert.equal(back.mode, 'ppp-kinematic');
  assert.equal(back.fields.pppCorr, 'madoca');
  assert.equal(back.fields.enableAr, true);
  assert.equal(back.fields.ratio, '1.5');
  assert.equal(back.extra, '');

  const custom = importOptionsToml('[gnss_ppp]\nar_method = "per-freq"\nconvergence_policy = "legacy-3d"\n');
  assert.equal(custom.fields.pppCorr, 'madoca');
  assert.equal(custom.extra, '--convergence-policy legacy-3d');

  const clas = exportOptionsToml({ mode: 'ppp-static', corrections: 'clas', clasL6: 'x.l6', enableAr: true, extra: '' });
  assert.deepEqual(parseFlatToml(clas).sections.gnss_ppp, [['kinematic', false], ['clas_osr', true]]);
  assert.equal(importOptionsToml(clas).fields.pppCorr, 'clas');
});

test('Galileo HAS commands, page log sniffing and options', () => {
  const page = '2353\t579600\t 19\t6\t 62\tfffebcef0ffb098ee4079ec8f795ed3eb0783f84b3955b21fb431479ed3cb396e405431314794312b07ae404f3f8b3979ec9fb400b7bb72ee9fccae948000000\n';
  assert.equal(sniffKind('046r_gale6.txt', new TextEncoder().encode(page)), 'has');
  assert.equal(sniffKind('log.bin', new Uint8Array([0x24, 0x40, 0x10, 0x20])), 'sbf');
  assert.equal(sniffKind('x.sbf', new Uint8Array()), 'sbf');
  assert.equal(sniffKind('idd2023229c.rtc', new Uint8Array([0xd3, 0x00, 0xf1])), 'rtcm');

  const common = { rover: 'OBE42023229c.obs', nav: 'OBE42023229c.nav', kml: false };
  const idd = buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'has-idd', hasIdd: 'idd2023229c.rtc', enableAr: true });
  assert.equal(idd.commandLine,
    'gnss ppp --obs OBE42023229c.obs --nav OBE42023229c.nav --ssr-rtcm idd2023229c.rtc --ssr-rtcm-profile has-idd '
    + '--out OBE42023229c_has.pos --static --summary-json OBE42023229c_has_summary.json');
  assert.deepEqual(idd.inputs, ['OBE42023229c.obs', 'OBE42023229c.nav', 'idd2023229c.rtc']);
  const sis = buildPostCommand({
    ...common, mode: 'ppp-kinematic', corrections: 'has-sis', hasPages: '046r_gale6.txt', hasPagesFormat: 'cssrlib', maxEpochs: '600',
  });
  assert.match(sis.commandLine, /--has-pages 046r_gale6\.txt --has-pages-format cssrlib --out OBE42023229c_has\.pos --kinematic --max-epochs 600/);
  assert.match(buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'has-sis', hasPages: 'r.ubx', hasPagesFormat: 'ubx' }).commandLine,
    /--has-pages r\.ubx --has-pages-format ubx/);
  assert.throws(() => buildPostCommand({ ...common, nav: '', mode: 'ppp-static', corrections: 'has-idd', hasIdd: 'x.rtc' }),
    /Galileo HAS needs a navigation file/);
  assert.throws(() => buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'has-idd' }), /needs an RTCM 3 SSR file/);
  assert.throws(() => buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'has-sis' }), /needs a page log/);
  assert.throws(() => buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'has-sis', hasPages: 'p', hasPagesFormat: 'novatel' }),
    /unknown HAS page log format/);
  assert.equal(defaultPosName('OBE4.obs', 'ppp-kinematic', 'has-sis'), 'OBE4_has.pos');

  const iddToml = exportOptionsToml({ mode: 'ppp-static', corrections: 'has-idd', hasIdd: 'x.rtc', enableAr: true, extra: '' });
  assert.deepEqual(parseFlatToml(iddToml).sections.gnss_ppp, [['kinematic', false], ['ssr_rtcm_profile', 'has-idd']]);
  assert.equal(importOptionsToml(iddToml).fields.pppCorr, 'has-idd');
  const sisToml = exportOptionsToml({ mode: 'ppp-kinematic', corrections: 'has-sis', hasPages: 'r.ubx', hasPagesFormat: 'ubx', extra: '' });
  assert.deepEqual(parseFlatToml(sisToml).sections.gnss_ppp, [['kinematic', true], ['has_pages_format', 'ubx']]);
  const back = importOptionsToml(`${sisToml}has_pages = "logs/r.ubx"\n`);
  assert.equal(back.fields.pppCorr, 'has-sis');
  assert.equal(back.extra, '');
  assert.deepEqual(back.files, { has_pages: 'r.ubx' });
});

test('BeiDou PPP-B2b commands, message log sniffing and options', () => {
  // cssrlib logs B2b messages like HAS pages; the PRN (a BDS GEO) tells them apart.
  const b2b = `2353\t579600\t 59\t34\t 64\t11ddf849028029201204001100058055${'0'.repeat(96)}\n`;
  assert.equal(sniffKind('046r_bdsb2b.txt', new TextEncoder().encode(b2b)), 'b2b');
  const has = '2353\t579600\t 19\t6\t 62\tfffebcef0ffb098ee4079ec8f795ed3eb0783f84b3955b21fb431479ed3cb396e405431314794312b07ae404f3f8b3979ec9fb400b7bb72ee9fccae948000000\n';
  assert.equal(sniffKind('046r_gale6.txt', new TextEncoder().encode(has)), 'has');

  const common = { rover: '046r_rnx.obs', nav: '046r_rnx.nav', kml: false };
  const run = buildPostCommand({
    ...common, mode: 'ppp-static', corrections: 'b2b', b2bLog: '046r_bdsb2b.txt', antex: 'igs20.atx', elevationMask: '10',
  });
  assert.equal(run.commandLine,
    'gnss ppp --obs 046r_rnx.obs --nav 046r_rnx.nav --b2b 046r_bdsb2b.txt --antex igs20.atx --out 046r_rnx_b2b.pos '
    + '--static --elevation-mask 10 --summary-json 046r_rnx_b2b_summary.json');
  assert.deepEqual(run.inputs, ['046r_rnx.obs', '046r_rnx.nav', '046r_bdsb2b.txt', 'igs20.atx']);
  assert.throws(() => buildPostCommand({ ...common, mode: 'ppp-static', corrections: 'b2b' }), /needs a B2b message log/);
  assert.throws(() => buildPostCommand({ ...common, nav: '', mode: 'ppp-static', corrections: 'b2b', b2bLog: 'x.txt' }),
    /BeiDou PPP-B2b needs a navigation file/);
  assert.equal(defaultPosName('046r_rnx.obs', 'ppp-kinematic', 'b2b'), '046r_rnx_b2b.pos');

  const toml = exportOptionsToml({ mode: 'ppp-static', corrections: 'b2b', b2bLog: 'x.txt', enableAr: true, extra: '' });
  assert.deepEqual(parseFlatToml(toml).sections.gnss_ppp, [['kinematic', false], ['b2b_prn', '0']]);
  const back = importOptionsToml(`${toml}b2b = "logs/046r_bdsb2b.txt"\n`);
  assert.equal(back.fields.pppCorr, 'b2b');
  assert.equal(back.extra, '');
  assert.deepEqual(back.files, { b2b: '046r_bdsb2b.txt' });
  // Another GEO PRN is passed through as an option.
  assert.equal(importOptionsToml('[gnss_ppp]\nb2b_prn = 60\n').extra, '--b2b-prn 60');
});

test('PPP convergence vs a fixed reference point', () => {
  assert.deepEqual(parsePoint('4186704.2262 834903.7677 4723664.9337'), [4186704.2262, 834903.7677, 4723664.9337]);
  assert.deepEqual(parsePoint('4186704.2262, 834903.7677, 4723664.9337'), [4186704.2262, 834903.7677, 4723664.9337]);
  const xyz = parsePoint('35 139 100');
  const back = ecefToLlh(...xyz);
  assert.ok(Math.abs(back[0] - 35) < 1e-9 && Math.abs(back[1] - 139) < 1e-9 && Math.abs(back[2] - 100) < 1e-6);
  assert.throws(() => parsePoint('1 2'), /reference point/);
  assert.throws(() => parsePoint('a b c'), /reference point/);

  // A static run converging to the point: horizontal offset 1 m -> 0.05 m,
  // up 0.5 m -> 0.1 m, one epoch per minute for an hour.
  const truth = llhToEcef(35, 139, 100);
  const frame = enuFrame(35, 139, 100);
  const t = Array.from({ length: 61 }, (_, i) => 1e9 + 60 * i);
  const rows = t.map((time, i) => {
    const scale = Math.exp(-i / 8);
    const e = 0.05 + 0.95 * scale; const u = 0.1 + 0.4 * scale;
    // Invert the ENU offset back to ECEF with the frame's transpose.
    const lat = 35 * Math.PI / 180; const lon = 139 * Math.PI / 180;
    const dx = -Math.sin(lon) * e + Math.cos(lat) * Math.cos(lon) * u;
    const dy = Math.cos(lon) * e + Math.cos(lat) * Math.sin(lon) * u;
    const dz = Math.sin(lat) * u;
    return `${Math.floor(time / 604800)} ${(time % 604800).toFixed(3)} ${truth[0] + dx} ${truth[1] + dy} ${truth[2] + dz} 0 0 0 6 10 1.0 0.0`;
  });
  const sol = parseSolution('ppp.pos', `% Columns: GPS_Week GPS_TOW X(m) Y(m) Z(m) Lat(deg) Lon(deg) Height(m) Status Satellites PDOP Ratio\n${rows.join('\n')}\n`);
  const ref = pointSolution('fixed point', truth, sol.t);
  assert.equal(ref.n, sol.n);
  const err = referenceErrors(sol, ref, [35, 139, 100]);
  assert.ok(Math.abs(err.e[60] - (0.05 + 0.95 * Math.exp(-60 / 8))) < 1e-6);
  assert.ok(Math.abs(frame(...truth)[0]) < 1e-9);
  const conv = convergenceSummary(sol, err, 0.2, 0.4);
  // H < 0.2 m once 0.95 e^(-i/8) < 0.15: i >= 15 (15 min); |U| < 0.4 m once 0.4 e^(-i/8) < 0.3: i >= 3.
  assert.equal(conv.horizontalS, 15 * 60);
  assert.equal(conv.verticalS, 3 * 60);
  assert.deepEqual(conv.checkpoints.map((c) => c.minutes), [10, 30, 60]);
  assert.ok(Math.abs(conv.checkpoints[1].at.h - Math.hypot(0.05 + 0.95 * Math.exp(-30 / 8), 0)) < 1e-6);
  assert.equal(convergenceSummary(sol, err, 0.01, 0.4).horizontalS, null); // never under 1 cm
  assert.equal(errorAtElapsed(sol.t, err, 7200), null);                   // beyond the run
  // Unmatched epochs (no reference) are skipped, not counted as failures.
  const gaps = { e: Float64Array.from(err.e), n: err.n, u: err.u };
  gaps.e[60] = NaN;
  assert.equal(convergenceTime(sol.t, (i) => (Number.isFinite(gaps.e[i]) ? Math.hypot(gaps.e[i], gaps.n[i]) < 0.2 : null)), 15 * 60);
});

test('run problems: the error lines and the warning count of a log', () => {
  const lines = [
    ['out', 'libgnss++ post-process solver'],
    ['err', 'Warning: rover.obs:14: unreadable observation epoch skipped'],
    ['err', 'Warning: rover.obs:98: unreadable observation epoch skipped'],
    ['err', 'Error: cannot open navigation file: base.nav (no such file)'],
    ['err', 'Error: cannot open navigation file: base.nav (no such file)'],
    ['out', 'Usage: gnss_solve --rover <file>'],
  ];
  assert.deepEqual(runProblems(lines), {
    errors: ['cannot open navigation file: base.nav (no such file)'], warnings: 2,
  });
  assert.deepEqual(runProblems([['err', 'Argument error: --max-epochs must be >= 0 (0: no limit)']]).errors,
    ['--max-epochs must be >= 0 (0: no limit)']);
  assert.deepEqual(runProblems([['err', 'Error (invalid_argument): invalid number for --ratio: abc']]).errors,
    ['invalid number for --ratio: abc']);
  // Words inside a line are not a status line.
  assert.deepEqual(runProblems([['out', 'SPP QC: outliers=0 Error budget ok'], ['out', 'Done']]),
    { errors: [], warnings: 0 });
});

test('canyon demo: signal-sim -> signal-rx -> spp and spp --urban-canyon-map', () => {
  const cmds = buildCanyonCommands({
    nav: 'signal_sim.nav', azimuth: '45', halfWidth: '10', height: '25', offset: '-4', duration: '3', cn0: '45',
  });
  assert.equal(cmds.sim.tool, 'gnss_signal_sim');
  assert.equal(cmds.sim.commandLine,
    'gnss signal-sim --nav signal_sim.nav --out canyon.bin --receiver-llh 35.6812 139.7671 40 --gps-week 2324 '
    + '--tow 187199.5 --duration 3 --cn0 45 --seed 1 --urban-canyon 45 10 25 --canyon-cross-offset -4 '
    + '--summary-json canyon_sim.json --quiet');
  assert.deepEqual(cmds.sim.inputs, ['signal_sim.nav']);
  assert.deepEqual(cmds.sim.outputs, ['canyon.bin', 'canyon_sim.json']);
  assert.equal(cmds.rx.commandLine,
    'gnss signal-rx --iq canyon.bin --gps-week 2324 --obs-out canyon.obs --interval 0.5 --quiet');
  assert.deepEqual(cmds.rx.args.slice(0, 2), ['--iq', '/in/canyon.bin']);
  assert.equal(cmds.spp.commandLine,
    'gnss spp --obs canyon.obs --nav signal_sim.nav --out canyon_spp.pos --elevation-mask-deg 5');
  const map = cmds.map.args;
  const i = map.indexOf('--urban-canyon-map');
  assert.ok(i > 0);
  assert.deepEqual(map.slice(i + 4, i + 7), ['45', '10', '25']);
  assert.equal(map[map.indexOf('--out') + 1], '/out/canyon_map.pos');

  // The centre line is 4 m to the antenna's right (offset -4 = 4 m left of it).
  const [lat, lon, h] = canyonCentreLine(CANYON_SCENE, 45, -4);
  assert.equal(h, 40);
  assert.equal(map[i + 1], String(Number(lat.toFixed(9))));
  const toEnu = enuFrame(CANYON_SCENE.lat, CANYON_SCENE.lon, CANYON_SCENE.height);
  const [e, n, u] = toEnu(...llhToEcef(lat, lon, h));
  assert.ok(Math.abs(e - 4 * Math.cos(Math.PI / 4)) < 1e-3 && Math.abs(n + 4 * Math.sin(Math.PI / 4)) < 1e-3, `${e} ${n}`);
  assert.ok(Math.abs(u) < 1e-3);

  // Map errors: azimuth in degrees, width / height as fractions.
  const wrong = buildCanyonCommands({
    nav: 'n.nav', azimuth: 175, halfWidth: 10, height: 25, mapAzimuthError: 10, mapWidthError: 0.2, mapHeightError: -0.1,
  }).map.args;
  const j = wrong.indexOf('--urban-canyon-map');
  assert.deepEqual(wrong.slice(j + 4, j + 7), ['185', '12', '22.5']);
  assert.ok(!buildCanyonCommands({ nav: 'n.nav', azimuth: 0, halfWidth: 10, height: 25 }).sim.args.includes('--canyon-cross-offset'));

  assert.throws(() => buildCanyonCommands({ azimuth: 0, halfWidth: 10, height: 25 }), /navigation/);
  assert.throws(() => buildCanyonCommands({ nav: 'n', azimuth: 0, halfWidth: 10, height: 25, offset: 9.8 }), /walls/);
  assert.throws(() => buildCanyonCommands({ nav: 'n', azimuth: 'x', halfWidth: 10, height: 25 }), /azimuth/);
});

test('canyon demo: summary, errors and skyline', () => {
  const sats = parseCanyonSummary(JSON.stringify({
    satellites: [
      { prn: 5, elevation_deg: 38.2, azimuth_deg: 291.5, propagation: 'NLOS', echo_excess_m: 14.1 },
      { prn: 11, elevation_deg: 82.7, azimuth_deg: 19.6, propagation: 'LOS', echo_excess_m: 0 },
    ],
  }));
  assert.deepEqual(sats[0], { prn: 5, el: 38.2, az: 291.5, kind: 'NLOS', excess: 14.1 });
  assert.equal(sats[1].kind, 'LOS');

  const truth = llhToEcef(CANYON_SCENE.lat, CANYON_SCENE.lon, CANYON_SCENE.height);
  const sol = { n: 2, x: [truth[0], truth[0]], y: [truth[1], truth[1]], z: [truth[2], truth[2] + 10] };
  const errors = canyonErrors(sol, CANYON_SCENE);
  assert.ok(Math.hypot(...errors[0]) < 1e-6);
  assert.ok(Math.abs(Math.hypot(...errors[1]) - 10 * Math.cos(CANYON_SCENE.lat * Math.PI / 180)) < 1e-3);
  assert.equal(rms2d([]), null);
  assert.ok(Math.abs(rms2d([[3, 4], [0, 0]]) - Math.sqrt(12.5)) < 1e-12);

  // North-south street, 10 m to each wall, walls 10 m up: 45 deg across it,
  // open along it; an offset to the right lowers the left wall.
  const street = { azimuth: 0, halfWidth: 10, height: 10, offset: 0 };
  assert.ok(Math.abs(skylineElevation(street, 90) - 45) < 1e-9);
  assert.ok(Math.abs(skylineElevation(street, 270) - 45) < 1e-9);
  assert.equal(skylineElevation(street, 0), 0);
  const right = { ...street, offset: 5 };
  assert.ok(skylineElevation(right, 90) > 45 && skylineElevation(right, 270) < 45);
});

// ---------------------------------------------------------------- interference check
const ROOT = fileURLToPath(new URL('../..', import.meta.url));

test('log check: the same episodes as the Python tool', async () => {
  for (const [name, phone, expected] of [
    ['interference/pixel5a_spoof.txt', true, ['false_signals']],
    ['interference/bus_normal.txt', true, []],
  ]) {
    const path = join(ROOT, 'tests/fixtures', name);
    const log = await readLog(new Blob([readFileSync(path)]));
    const report = checkInterference(log.epochs, log.phone);
    assert.equal(log.phone, phone);
    assert.deepEqual(report.episodes.map((e) => e.suspicion), expected);
    assert.ok(log.track.length > 100);
    const out = join(mkdtempSync(join(tmpdir(), 'interference-')), 'check.json');
    execFileSync('python3', [join(ROOT, 'scripts/report/interference_check.py'), '--rover-obs', path, '--out', out]);
    const python = JSON.parse(readFileSync(out, 'utf8'));
    for (const e of python.episodes) delete e.signs.motion_excess_m; // needs a wheel speed
    assert.deepEqual(report.episodes, python.episodes);
    assert.equal(report.duration_s, python.duration_s);
  }
});

test('log check: receiver RINEX with a jamming-like minute, as in Python', async () => {
  // Eight satellites for 600 s; from 300 s on every range drifts off its Doppler and weakens for 60 s.
  const lines = ['     3.04           OBSERVATION DATA    G                   RINEX VERSION / TYPE',
    'G    3 C1C D1C S1C                                          SYS / # / OBS TYPES',
    '                                                            END OF HEADER'];
  for (let s = 0; s < 600; s += 1) {
    const bad = s >= 300 && s < 360;
    lines.push(`> 2024 07 23 ${String(Math.floor(s / 3600)).padStart(2, '0')} ${String(Math.floor(s / 60)).padStart(2, '0')} ${(s % 60).toFixed(7).padStart(10)}  0  8`);
    for (let k = 1; k <= 8; k += 1) {
      const code = 2.2e7 + k * 1e5 + (bad ? ((s * k * 7919) % 97) * 3 : 0);
      lines.push(`G0${k}${code.toFixed(3).padStart(14)}  ${(0).toFixed(3).padStart(14)}  ${(45 - (bad ? 12.25 : 0)).toFixed(3).padStart(14)}  `);
    }
  }
  const dir = mkdtempSync(join(tmpdir(), 'interference-'));
  writeFileSync(join(dir, 'rover.obs'), `${lines.join('\n')}\n`);
  const log = await readLog(new Blob([lines.join('\n')]));
  const report = checkInterference(log.epochs, log.phone);
  assert.deepEqual(report.episodes.map((e) => [e.suspicion, e.start_s, e.end_s]), [['interference', 300, 361]]);
  execFileSync('python3', [join(ROOT, 'scripts/report/interference_check.py'), '--rover-obs', join(dir, 'rover.obs'), '--out', join(dir, 'check.json')]);
  const python = JSON.parse(readFileSync(join(dir, 'check.json'), 'utf8'));
  for (const e of python.episodes) delete e.signs.motion_excess_m;
  assert.deepEqual(report.episodes, python.episodes);
});

test('log check: damaged and empty input', async () => {
  const read = (text) => readLog(new Blob([text]));
  assert.equal((await read('')).epochs.size, 0);
  assert.throws(() => checkInterference(new Map()), /no observation epochs/);
  const fixture = readFileSync(join(ROOT, 'tests/fixtures/interference/pixel5a_spoof.txt'), 'utf8').split('\n').slice(0, 40).join('\n');
  const cut = await read(`${fixture.slice(0, -60)}\nRaw,1,x,,\nRaw,\n`);
  assert.ok(cut.epochs.size >= 1);
  assert.equal(clock(3675), '1:01:15');
});

// ---------------------------------------------------------------- visibility map / spoofing
test('visibility map: gnss city-visibility over a bundled place', () => {
  const grid = buildCityVisibilityCommand({ spot: 'shibuya' });
  assert.equal(grid.commandLine,
    'gnss city-visibility --nav sky_2024205.nav --city-model city_shibuya.gml --center 35.6595 139.7005 '
    + '--radius 250 --step 5 --out shibuya_sky.json --quiet');
  assert.deepEqual(grid.inputs, [SKY_NAV, 'city_shibuya.gml']);
  assert.deepEqual(grid.outputs, ['shibuya_sky.json']);
  assert.equal(grid.args[grid.args.indexOf('--city-model') + 1], '/in/city_shibuya.gml');

  const point = buildCityVisibilityCommand({ spot: 'umeda', nav: 'my.nav', point: [34.70261234567, 135.4961], systems: 'gej', mask: 15 });
  assert.equal(point.commandLine,
    'gnss city-visibility --nav my.nav --city-model city_umeda.gml --center 34.7025 135.4959 --radius 250 --step 5 '
    + '--elevation-mask-deg 15 --systems GEJ --point 34.7026123 135.4961 --point-json umeda_point.json --quiet');
  assert.deepEqual(point.outputs, ['umeda_point.json']);
  assert.match(buildCityVisibilityCommand({ spot: 'marunouchi', start: '2024-07-23T03:00', intervalMin: 30, hours: 6 }).commandLine,
    /--start 2024-07-23T03:00 --hours 6 --interval-min 30 --out/);
  assert.throws(() => buildCityVisibilityCommand({ spot: 'nowhere' }), /unknown place/);
  assert.throws(() => buildCityVisibilityCommand({ spot: 'umeda', systems: 'GX' }), /systems/);
  assert.throws(() => buildCityVisibilityCommand({ spot: 'umeda', radius: 900 }), /Radius/);
  assert.throws(() => buildCityVisibilityCommand({ spot: 'umeda', start: '2024-07-23 03:00' }), /start/);
  for (const spot of Object.values(SKY_SPOTS)) {
    const dir = { plateau: 'plateau', osm: 'osm' }[spot.source];
    assert.ok(readFileSync(new URL(`tests/fixtures/${dir}/${spot.file.replace('city_', '').replace('.gml', '_lod1.gml')}`, root)).length > 1000);
    assert.ok(Number.isInteger(spot.tz) && /^[A-Z]{3}$/.test(spot.tzName), spot.en);
  }
  // PLATEAU in Japan, OpenStreetMap elsewhere, each in its own local time.
  assert.deepEqual(Object.entries(SKY_SPOTS).filter(([, s]) => s.source === 'osm').map(([k]) => k),
    ['midtown', 'cityoflondon', 'central', 'rafflesplace']);
  assert.equal(SKY_SPOTS.shibuya.tzName, 'JST');
  assert.match(buildCityVisibilityCommand({ spot: 'midtown' }).commandLine,
    /--city-model city_midtown.gml --center 40.7553 -73.9855 --radius 250/);
});

// A 3 x 3 grid with one building cell and two time steps.
const TINY_GRID = {
  center: { lat: 35.0, lon: 139.0, ground_height_m: 40 },
  radius_m: 10, step_m: 5, n: 3, antenna_height_m: 1.5, elevation_mask_deg: 10, systems: 'GRECJ', open_cells: 4,
  times: [{ utc: '2024-07-23T00:00:00Z', week: 2324, tow: 172818, satellites: 30 },
    { utc: '2024-07-23T05:00:00Z', week: 2324, tow: 190818, satellites: 32 }],
  mean_los_fraction: [0.5, 0.25],
  cells: [2, 0, 2, 0, 1, 0, 2, 0, 2],
  los: [[-1, 20, -1, 10, -1, 15, -1, 15, -1], [-1, 3, -1, 8, -1, 8, -1, 13, -1]],
  pdop_x10: [[-1, 15, -1, 25, -1, 20, -1, 20, -1], [-1, 0, -1, 120, -1, 60, -1, 40, -1]],
  buildings: [{ height_m: 30, top_m: 70, ring: [[-2, -2], [2, -2], [2, 2], [-2, 2]] }],
};

test('visibility map: grid parsing, cells, classes and the day statistics', () => {
  const grid = parseCityGrid(JSON.stringify(TINY_GRID));
  assert.equal(grid.half, 1);
  assert.equal(cellIndex(grid, 0, 0), 4);
  assert.equal(cellIndex(grid, 5, 0), 5);
  assert.equal(cellIndex(grid, 0, -5), 1);
  assert.equal(cellIndex(grid, 20, 0), -1);
  const [e, n] = toLocal(grid, ...toLatLon(grid, 12.5, -7.5));
  assert.ok(Math.abs(e - 12.5) < 1e-6 && Math.abs(n + 7.5) < 1e-6);
  assert.equal(losClass(3).en, 'no fix');
  assert.equal(losClass(4).en, 'very few');
  assert.equal(losClass(40).en, 'very many');
  assert.equal(pdopClass(0).en, '> 10 / none');
  assert.equal(pdopClass(15).en, '≤ 1.5');
  assert.equal(pdopClass(45).en, '≤ 5');
  const stats = timeStats(grid);
  assert.equal(stats.length, 2);
  assert.equal(stats[0].meanLos, 15);
  assert.equal(stats[1].noFixShare, 0.25);
  assert.deepEqual(bestAndWorst(stats), { best: 0, worst: 1 });
  assert.equal(localClock('2024-07-23T05:00:00Z'), '14:00');
  assert.equal(localClock('2024-07-23T23:30:00Z'), '08:30');
  assert.equal(timeIndexForHour(grid, 14), 1);
  assert.equal(timeIndexForHour(grid, 9), 0);
  assert.equal(localClock('2024-07-23T17:00:00Z', SKY_SPOTS.midtown.tz), '13:00');
  assert.equal(localClock('2024-07-23T02:00:00Z', -4), '22:00');
  assert.equal(timeIndexForHour(grid, 1, -4), 1);
  assert.equal(timeIndexForHour(grid, 20, -4), 0);
  assert.throws(() => parseCityGrid('{"n": 2, "cells": [0]}'), /not a city-visibility grid/);
});

test('spoofing demo: signal-sim with a spoofer -> signal-rx checks -> spp', () => {
  const cmds = buildSpoofCommands({ nav: 'signal_sim.nav', attack: true, target: 'tower', spoofCn0: 52 });
  assert.equal(cmds.sim.commandLine,
    'gnss signal-sim --nav signal_sim.nav --out spoof.bin --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 '
    + '--duration 3 --cn0 45 --seed 1 --cn0-elevation-loss 10 --spoof-llh 35.6586 139.7454 40 --spoof-cn0 52 '
    + '--summary-json spoof_sim.json --quiet');
  assert.equal(cmds.rx.commandLine,
    'gnss signal-rx --iq spoof.bin --gps-week 2324 --obs-out spoof.obs --interval 0.5 --summary-json spoof_rx.json '
    + '--acq-profile-json spoof_acq.json --quiet');
  assert.deepEqual(cmds.rx.outputs, ['spoof.obs', 'spoof_rx.json', 'spoof_acq.json']);
  assert.equal(cmds.spp.commandLine, 'gnss spp --obs spoof.obs --nav signal_sim.nav --out spoof_spp.pos --elevation-mask-deg 5');
  const clean = buildSpoofCommands({ nav: 'signal_sim.nav', attack: false, target: 'tower' });
  assert.doesNotMatch(clean.sim.commandLine, /spoof-/);
  assert.match(buildSpoofCommands({ nav: 'n', attack: true, target: 'fuji', spoofOnly: true }).sim.commandLine,
    /--spoof-llh 35.3606 138.7274 3776 --spoof-cn0 50 --spoof-only/);
  assert.throws(() => buildSpoofCommands({ nav: 'n', attack: true, target: 'moon' }), /unknown spoofing target/);
  assert.throws(() => buildSpoofCommands({ nav: 'n', attack: true, target: 'tower', spoofCn0: 90 }), /Spoofer C\/N0/);
  assert.throws(() => buildSpoofCommands({ attack: false }), /navigation/);
  assert.equal(Object.keys(SPOOF_TARGETS).length, 4);
});

test('spoofing demo: jammers and the notch', () => {
  const cw = buildSpoofCommands({ nav: 'n', attack: false, jam: 'cw', jamJs: '40' });
  assert.match(cw.sim.commandLine, /--cn0-elevation-loss 10 --jam cw --jam-js 40 --jam-offset-hz 100000 --agc --summary-json/);
  assert.match(cw.rx.commandLine, /--spectrum-json spoof_spectrum.json --quiet$/);
  assert.ok(cw.rx.outputs.includes('spoof_spectrum.json'));
  const chirp = buildSpoofCommands({ nav: 'n', attack: true, target: 'tower', jam: 'chirp', jamJs: 30, notch: true });
  assert.match(chirp.sim.commandLine, /--spoof-cn0 50 --jam chirp --jam-js 30 --agc/);
  assert.match(chirp.rx.commandLine, /--notch/);
  // The notch belongs to the jammer: without one the commands stay as they were.
  assert.doesNotMatch(buildSpoofCommands({ nav: 'n', jam: '', notch: true }).rx.commandLine, /notch|spectrum/);
  assert.throws(() => buildSpoofCommands({ nav: 'n', jam: 'laser' }), /unknown jammer/);
  assert.throws(() => buildSpoofCommands({ nav: 'n', jam: 'cw', jamJs: 200 }), /J\/S/);

  const v = jammingVerdict({
    interference: { detected: true, excess_power_db: 21.5, peak_frequency_hz: 100000, notch: true },
    channels: [{ prn: 5, frame_synced: true }, { prn: 6, frame_synced: false }],
  });
  assert.deepEqual(v, { detected: true, excessDb: 21.5, peakKhz: 100, notch: true, synced: 1 });
  assert.equal(jammingVerdict({}).detected, false);
  // Thermal noise (RMS 1 per component, times the scale, less the AGC drop) is 0 dB.
  const s = spectrumOverNoise({ first_hz: -1024000, step_hz: 8000, input_db: [10 * Math.log10(2 * 256) - 20, 40] }, { scale: 16, agc_gain_drop_db: 20 });
  assert.ok(Math.abs(s.input[0]) < 1e-9);
  assert.deepEqual(s.khz, [-1024, -1016]);
  assert.equal(s.notched, null);
});

test('spoofing demo at the visitor\'s own position: scene and offset targets', () => {
  const here = spoofSceneAt(51.50071234, -0.1246, null, new Date(Date.UTC(2026, 11, 18, 15, 42)));
  assert.deepEqual({ ...here }, {
    lat: 51.500712, lon: -0.1246, height: 0, week: 2324, tow: 3600 * 15 + 18 + 2 * 86400 - 0.5, hour: 15, nav: SKY_NAV,
  });
  // 00:xx UTC moves to 01:00 (the start of the ephemeris day leaves too few satellites).
  assert.equal(spoofSceneAt(35, 135, 50, new Date(Date.UTC(2026, 0, 1, 0, 10))).hour, 1);
  assert.throws(() => spoofSceneAt(95, 0, 0), /not a position/);
  assert.throws(() => spoofSceneAt('x', 0, 0), /not a number/);
  const cmds = buildSpoofCommands({ nav: here.nav, attack: true, target: 'e3k' }, here);
  assert.equal(cmds.sim.commandLine,
    'gnss signal-sim --nav sky_2024205.nav --out spoof.bin --receiver-llh 51.500712 -0.1246 0 --gps-week 2324 --tow 226817.5 '
    + '--duration 3 --cn0 45 --seed 1 --cn0-elevation-loss 10 --spoof-offset 3000 0 0 --spoof-cn0 50 '
    + '--summary-json spoof_sim.json --quiet');
  assert.match(cmds.spp.commandLine, /--nav sky_2024205.nav/);
  assert.deepEqual(Object.keys(SPOOF_OFFSETS), ['n300', 'e3k', 's30k', 'w300k']);
});

test('spoofing demo in a city street: ray-traced street, then the spoofer', () => {
  const prep = buildSpoofCityCommands('midtown');
  assert.equal(prep.grid.commandLine, 'gnss city-visibility --nav sky_2024205.nav --city-model city_midtown.gml '
    + '--center 40.755659 -73.986449 --radius 160 --step 50 --hours 1 --out spoof_city.json --quiet');
  assert.equal(prep.point.commandLine, 'gnss city-visibility --nav sky_2024205.nav --city-model city_midtown.gml '
    + '--center 40.755659 -73.986449 --radius 160 --point 40.755659 -73.986449 --point-json spoof_point.json --paths --quiet');
  assert.throws(() => buildSpoofCityCommands('atlantis'), /unknown place/);
  const point = { lat: 40.755659, lon: -73.986449, antenna_up_m: 38.19951, times: [{ utc: '2024-07-23T17:00:00Z', week: 2324, tow: 233118 }] };
  const sc = spoofSceneInCity('midtown', point, 0);
  assert.deepEqual({ ...sc }, {
    lat: 40.755659, lon: -73.986449, height: 38.2, week: 2324, tow: 233117.5, nav: SKY_NAV, city: 'city_midtown.gml', spot: 'midtown',
  });
  assert.throws(() => spoofSceneInCity('midtown', point, 3), /no time step/);
  const cmds = buildSpoofCommands({ nav: sc.nav, attack: true, target: 'n300' }, sc);
  assert.match(cmds.sim.commandLine, /--receiver-llh 40.755659 -73.986449 38.2 --gps-week 2324 --tow 233117.5 .*--cn0-elevation-loss 10 --city-model city_midtown.gml --spoof-offset 0 300 0 --spoof-cn0 50/);
  assert.deepEqual(cmds.sim.inputs, ['sky_2024205.nav', 'city_midtown.gml']);
});

test('spoofing demo: verdict, featured channel and the offset to the fake place', () => {
  const summary = {
    channels: [
      { prn: 5, peak_to_noise: 33, second_peak_to_noise: 3, second_peak: false, cn0_dbhz: 47 },
      { prn: 6, peak_to_noise: 37, second_peak_to_noise: 10.3, second_peak: true, cn0_dbhz: 46.7 },
      { prn: 11, peak_to_noise: 48, second_peak_to_noise: 12.4, second_peak: true, cn0_dbhz: 47.4 },
    ],
    spoofing: { alarm: true, duplicate_alarm: true, duplicate_prns: [6, 11], power_alarm: false, cn0_mean_dbhz: 47, cn0_std_db: 0.3 },
  };
  const v = spoofVerdict(summary);
  assert.equal(v.alarm, true);
  assert.deepEqual(v.duplicatePrns, [6, 11]);
  assert.equal(v.channels, 3);
  assert.equal(featuredChannel(summary), 11);
  assert.equal(featuredChannel({ channels: [summary.channels[0]] }), 5);
  assert.equal(spoofVerdict({}).alarm, false);
  const off = offsetBetween([35.6812, 139.7671, 40], [35.6586, 139.7454, 40]);
  assert.ok(off.horizontal > 3000 && off.horizontal < 3300, String(off.horizontal));
  assert.ok(off.bearing > 200 && off.bearing < 230, String(off.bearing));
});

test('propagation page: ray-traced point and the signal-level check commands', () => {
  const point = buildCityVisibilityCommand({ spot: 'marunouchi', point: [35.681649, 139.763839], paths: true });
  assert.match(point.commandLine, /--point 35.681649 139.763839 --point-json marunouchi_point.json --paths --quiet$/);
  assert.doesNotMatch(buildCityVisibilityCommand({ spot: 'marunouchi', paths: true }).commandLine, /--paths/);
  for (const spot of Object.values(SKY_SPOTS)) {
    assert.ok(Math.hypot(spot.demo[0] - spot.lat, spot.demo[1] - spot.lon) < 0.002, spot.en);
  }

  const cmds = buildPropagationCommands({
    spot: 'shibuya', lat: 35.659949, lon: 139.701219, height: 39.4321, week: 2324, tow: 187217.5,
  });
  assert.equal(cmds.sim.commandLine, 'gnss signal-sim --nav sky_2024205.nav --out prop.bin --receiver-llh 35.659949 139.701219 39.432 '
    + '--gps-week 2324 --tow 187217.5 --duration 3 --cn0 45 --seed 1 --city-model city_shibuya.gml --summary-json prop_sim.json --quiet');
  assert.deepEqual(cmds.sim.inputs, ['sky_2024205.nav', 'city_shibuya.gml']);
  assert.equal(cmds.rx.commandLine, 'gnss signal-rx --iq prop.bin --gps-week 2324 --obs-out prop.obs --interval 0.5 --quiet');
  assert.match(cmds.spp.commandLine, /^gnss spp --obs prop.obs --nav sky_2024205.nav --out prop_spp.pos --elevation-mask-deg 5$/);
  assert.match(cmds.map.commandLine, /--city-model city_shibuya.gml 35.659949 139.701219 39.432$/);
  assert.deepEqual(cmds.map.inputs, ['prop.obs', 'sky_2024205.nav', 'city_shibuya.gml']);
  assert.throws(() => buildPropagationCommands({ spot: 'mars', lat: 1, lon: 1, height: 1, week: 1, tow: 1 }), /unknown place/);
  assert.throws(() => buildPropagationCommands({ spot: 'umeda', week: 2324, tow: 1 }), /street point/);
  assert.throws(() => buildPropagationCommands({ spot: 'umeda', lat: 1, lon: 1, height: 1, tow: 1 }), /time/);
});

test('simulator page: commands, SigMF metadata and the comparison with the truth', () => {
  const points = [[35.681804, 139.762637, 41], [35.681438, 139.765477, 41.5]];
  const opts = { spot: 'marunouchi', points, week: 2324, tow: 187217.5, speed: 10, seconds: 20, prns: [5, 13], iq: true };
  const cmds = buildSimulatorCommands(opts);
  // Without the I/Q the simulator writes the observations itself.
  const quick = buildSimulatorCommands({ ...opts, iq: false });
  assert.equal(quick.sim.commandLine, cmds.sim.commandLine.replace('--out sim.bin', '--obs-out sim.obs --obs-bands L1 --obs-interval 0.5'));
  assert.equal(quick.rx, null);
  assert.equal(quick.spp.commandLine, cmds.spp.commandLine);
  assert.notEqual(buildSimulatorCommands({ ...opts, iq: false, interference: 'cw' }).rx, null);
  assert.equal(cmds.csv, '35.6818040,139.7626370,41.00\n35.6814380,139.7654770,41.50\n');
  assert.equal(cmds.sim.commandLine, 'gnss signal-sim --nav sky_2024205.nav --out sim.bin --track sim_route.csv --track-speed 10 --duration 20 '
    + '--gps-week 2324 --tow 187217.5 --cn0 45 --seed 1 --city-model city_marunouchi.gml --truth-csv sim_truth.csv --summary-json sim_summary.json --quiet');
  assert.deepEqual(cmds.sim.inputs, ['sky_2024205.nav', 'sim_route.csv', 'city_marunouchi.gml']);
  assert.equal(cmds.rx.commandLine, 'gnss signal-rx --iq sim.bin --gps-week 2324 --reacquire --prns 5,13 --obs-out sim.obs --interval 0.5 --quiet');
  assert.match(cmds.spp.commandLine, /^gnss spp --obs sim.obs --nav sky_2024205.nav --out sim.pos --elevation-mask-deg 5 --joint-fde 4$/);
  assert.equal(cmds.map.commandLine, 'gnss spp --obs sim.obs --nav sky_2024205.nav --out sim_map.pos --elevation-mask-deg 5 --joint-fde 4 '
    + '--city-model city_marunouchi.gml 35.6812 139.765 41 --city-filter --city-terrain 1.5');
  assert.equal(buildSimulatorCommands({ ...opts, interference: 'spoof' }).map, null);
  // QZSS: in the signals, the search and the map-aided fix, or in none of them.
  const names = ['G05', 'J02', 'J06', 'J07'];
  const qzss = buildSimulatorCommands({ ...opts, prns: names, qzss: true });
  assert.match(qzss.sim.commandLine, /--city-model city_marunouchi.gml --qzss --truth-csv/);
  assert.match(qzss.rx.commandLine, /--prns G05,J02,J07 /);
  assert.match(qzss.map.commandLine, /--city-terrain 1.5 --city-multi-gnss$/);
  assert.match(buildSimulatorCommands({ ...opts, prns: [], qzss: true }).rx.commandLine, /--reacquire --qzss /);
  const all = buildSimulatorCommands({ ...opts, prns: [...names, 'E11'], qzss: true, galileo: true });
  assert.match(all.sim.commandLine, / --qzss --galileo /);
  assert.match(all.rx.commandLine, /--prns G05,J02,J07,E11 /);
  const galileo = buildSimulatorCommands({ ...opts, prns: [], galileo: true });
  assert.match(galileo.rx.commandLine, /--reacquire --galileo /);
  assert.match(galileo.map.commandLine, /--city-multi-gnss$/);
  // BeiDou: only the satellites that send B1C (not C06 of BDS-2, not the GEO C60).
  const beidou = buildSimulatorCommands({ ...opts, prns: ['G05', 'C06', 'C21', 'C50', 'C60'], beidou: true });
  assert.match(beidou.sim.commandLine, / --beidou --truth-csv/);
  assert.match(beidou.rx.commandLine, /--prns G05,C21,C50 /);
  assert.match(beidou.map.commandLine, /--city-multi-gnss$/);
  assert.match(buildSimulatorCommands({ ...opts, prns: [], beidou: true }).rx.commandLine, /--reacquire --beidou /);
  const gps = buildSimulatorCommands({ ...opts, prns: [...names, 'E11', 'C21'] });
  assert.match(gps.rx.commandLine, /--prns G05 /);
  assert.doesNotMatch(gps.sim.commandLine + gps.rx.commandLine + gps.map.commandLine, /qzss|galileo|beidou|multi-gnss/);
  // The route (260 m) ends before 30 s are over.
  const short = buildSimulatorCommands({ ...opts, seconds: 30 }).duration;
  assert.ok(short > 25 && short < 26.1, String(short));
  assert.match(buildSimulatorCommands({ ...opts, interference: 'chirp', jamJs: 25 }).sim.commandLine, /--jam chirp --jam-js 25 --agc/);
  assert.match(buildSimulatorCommands({ ...opts, interference: 'spoof' }).sim.commandLine, /--spoof-offset 0 300 0 --spoof-cn0 55/);
  assert.throws(() => buildSimulatorCommands({ ...opts, points: points.slice(1) }), /two points/);
  assert.throws(() => buildSimulatorCommands({ ...opts, points: [points[0], [35.68181, 139.76264, 41]] }), /too short/);
  assert.throws(() => buildSimulatorCommands({ ...opts, interference: 'laser' }), /unknown interference/);
  assert.throws(() => buildSimulatorCommands({ ...opts, seconds: 60 }), /Length/);
  const open = buildSimulatorCommands({ ...opts, openSky: true });
  assert.doesNotMatch(open.sim.commandLine, /city-model/);
  assert.equal(open.map, null);
  // RTK: a base station 1 km north, always under an open sky; not with a spoofer.
  assert.equal(cmds.rtk, null);
  const { rtk } = buildSimulatorCommands({ ...opts, prns: ['G05', 'E11'], galileo: true, rtk: true });
  assert.equal(rtk.base.commandLine, 'gnss signal-sim --nav sky_2024205.nav --obs-out base.obs --obs-bands L1,L2,L5 --obs-interval 0.5 --obs-runs 16 '
    + '--receiver-llh 35.6907871 139.762637 71 --duration 20 --gps-week 2324 --tow 187217.5 --cn0 50 --seed 1001 --galileo --quiet');
  assert.deepEqual(rtk.base.outputs.slice(0, 2), ['base_1.obs', 'base_2.obs']);
  assert.deepEqual(rtk.levels.map((level) => level.bands), ['L1', 'L1,L2', 'L1,L2,L5']);
  const [, two] = rtk.levels;
  assert.match(two.rover.commandLine, /--obs-out rover2.obs --obs-bands L1,L2 --obs-interval 0.5 --obs-runs 16 --track sim_route.csv .* --city-model city_marunouchi.gml --galileo --quiet$/);
  assert.deepEqual([two.rover.outputs.length, two.rover.outputs[7], two.solves.length], [16, 'rover2_8.obs', 16]);
  assert.match(two.solves[7].commandLine, /^gnss solve --rover rover2_8.obs --base base_8.obs --nav sky_2024205.nav --out sim_rtk2_8.pos --no-kml --mode kinematic --preset robot --elevation-mask-deg 10 --base-ecef -39589\d\d\.\d+ 33500\d\d\.\d+ 37004\d\d\.\d+$/);
  // A jammer is on L1, and in the I/Q only: the runs start later and later instead.
  const jammed = buildSimulatorCommands({ ...opts, rtk: true, interference: 'cw' }).rtk;
  assert.deepEqual([jammed.levels.length, jammed.levels[0].rover, jammed.levels[0].solves.length], [1, null, 8]);
  assert.match(jammed.levels[0].solves[7].commandLine, /--rover sim.obs --base base_8.obs .* --skip-epochs 7$/);
  assert.equal(buildSimulatorCommands({ ...opts, rtk: true, interference: 'spoof' }).rtk, null);
  // Three runs over 2.5 s, started 0, 1 and 2 epochs late.
  const fix = (t, error, q = Q.FIX) => ({ s: t, error, q, e: t, n: 0 });
  const tries = rtkStats([[fix(0.5, 0.02), fix(1, 0.1, Q.FLOAT), fix(1.5, 0.02)], [fix(1.5, 0.04), fix(2, 0.02)], [fix(1.5, 1.2), fix(2.5, 0.9)]], 5, 0.5, 1);
  assert.deepEqual(tries.cells.map((c) => [c.share, c.wrong].map((v) => Math.round(v * 6))), [[6, 0], [0, 0], [4, 2], [2, 0], [0, 2]]);
  assert.ok(Math.abs(tries.rate - 0.4) < 1e-9 && Math.abs(tries.wrongRate - 2 / 15) < 1e-9 && Math.abs(tries.mean - 0.025) < 1e-9, JSON.stringify(tries));
  assert.deepEqual([[0, 0], [1, 0], [0.2, 0.3]].map(([share, wrong]) => rtkColor({ share, wrong })), [RTK_COLORS.none, 'rgb(56,189,248)', RTK_COLORS.wrong]);
  // Runs that all start at once.
  assert.ok(Math.abs(rtkStats([[fix(0.5, 0.02)], [], []], 5, 0.5).cells[0].share - 1 / 3) < 1e-9);
  assert.equal(rtkStats([[], []], 5, 0.5).mean, null);
  const sdr = gnssSdrConfig({ fileName: 'a.sigmf-data', galileo: true });
  assert.match(sdr, /^SignalSource.filename=a.sigmf-data$/m);
  assert.match(sdr, /^SignalSource.sampling_frequency=2048000$/m);
  assert.match(sdr, /1B/);
  assert.doesNotMatch(gnssSdrConfig({ fileName: 'a' }), /1B/);
  for (const bad of [0, 33, 'E37', 'J00', 'R05']) assert.throws(() => buildSimulatorCommands({ ...opts, prns: [bad], qzss: true, galileo: true }), /PRN/);

  const meta = sigmfMeta({ description: 'x', utc: '2024-07-23T04:00:00.000Z' });
  assert.equal(meta.global['core:datatype'], 'ci8');
  assert.equal(meta.captures[0]['core:frequency'], 1575.42e6);

  // The example drives are 200 m or more (20 s by car) and inside the city models.
  for (const [name, spot] of Object.entries(SKY_SPOTS)) {
    const local = (spot.drive || spot.route).map(([lat, lon]) => toLocal({ center: spot }, lat, lon));
    assert.ok(local.every(([e, n]) => Math.hypot(e, n) < 250), name);
    const length = local.slice(1).reduce((sum, [e, n], i) => sum + Math.hypot(e - local[i][0], n - local[i][1]), 0);
    assert.ok(length > 199 || !spot.drive, `${name}: ${length}`);
  }

  const flat = { center: { lat: 35.68, lon: 139.76 } };
  const truth = parseTruthCsv('header\n10.0,2324,35.68,139.76,40\n10.1,2324,35.68001,139.76,40\n', flat);
  assert.ok(Math.abs(truth[1].s - 0.1) < 1e-6 && Math.abs(truth[1].n - 1.1132) < 1e-6);
  const [x, y, z] = llhToEcef(35.68001, 139.76, 40);
  const { fixes, stats } = compareTracks(truth, { n: 2, t: [0, 0.1].map((s) => gpsSeconds(2324, 10) + s), x: [x, x], y: [y, y], z: [z, z] }, { week: 2324, tow: 10 }, flat);
  assert.ok(Math.abs(fixes[0].error - 1.1132) < 1e-3 && fixes[1].error < 1e-3);
  assert.ok(Math.abs(stats.max - 1.1132) < 1e-3 && stats.n === 2);
  assert.equal(compareTracks(truth, null, { week: 2324, tow: 10 }, flat).stats, null);
  assert.throws(() => parseTruthCsv('header\n', flat), /truth/);
});

test('propagation page: NLOS position error, scene and camera', () => {
  // Eight satellites around the sky, GPS and Galileo.
  const sats = [[0, 60], [90, 45], [180, 30], [270, 50], [45, 20], [135, 70], [225, 25], [315, 35]].map(([az, el], i) => ({
    id: `${i % 2 ? 'E' : 'G'}${String(i + 1).padStart(2, '0')}`, az, el, state: 'los', reflections: [],
  }));
  const zero = nlosError(sats);
  assert.ok(Math.hypot(zero.east, zero.north, zero.up) < 1e-9);
  assert.equal(zero.used, 8);
  // The same bias on every satellite of a system goes into its clock.
  const common = nlosError(sats.map((s) => (s.id[0] === 'G' ? { ...s, state: 'nlos', reflections: [{ excess_m: 20, at: [0, 0, 0] }] } : s)));
  assert.ok(common.horizontal < 1e-6 && Math.abs(common.up) < 1e-6);
  // One late satellite pulls the fix away from it.
  const one = nlosError(sats.map((s, i) => (i === 1 ? { ...s, state: 'nlos', reflections: [{ excess_m: 30, at: [0, 0, 0] }] } : s)));
  assert.ok(one.east < -1 && one.horizontal > 1, JSON.stringify(one));
  // Blocked satellites are left out; too few for a fix gives null.
  assert.equal(nlosError(sats.slice(0, 4)), null);
  assert.equal(nlosError(sats.map((s, i) => (i > 2 ? { ...s, state: 'blocked' } : s))), null);
  assert.deepEqual(stateCounts([{ state: 'los' }, { state: 'nlos' }, { state: 'nlos' }, { state: 'blocked' }]), { los: 1, nlos: 2, blocked: 1 });

  const pointJson = { sky: [{ satellites: [...sats, { id: 'C01', az: 0, el: 40, los: true }] }] };
  assert.equal(satellitesFor(pointJson, 0).length, 8);
  assert.equal(satellitesFor(pointJson, 0, 'G').length, 4);
  assert.deepEqual(errorSeries(pointJson), [0]);
  const d = direction(90, 0);
  assert.ok(Math.abs(d[0] - 1) < 1e-12 && Math.abs(d[1]) < 1e-12);

  const grid = { antenna_height_m: 1.5, buildings: [
    { height_m: 30, top_m: 70, ring: [[10, 10], [20, 10], [20, 20]] },
    { height_m: 30, top_m: 70, ring: [[900, 900], [910, 900], [910, 910]] },
  ] };
  const scene = localScene(grid, { east_m: 5, north_m: 5, antenna_up_m: 41.5 });
  assert.equal(scene.buildings.length, 1);
  assert.deepEqual(scene.buildings[0].ring[0], [5, 5]);
  assert.ok(Math.abs(scene.buildings[0].bottom + 1.5) < 1e-9 && Math.abs(scene.buildings[0].top - 28.5) < 1e-9);
  const cam = makeCamera({ yaw: 0, pitch: 30, zoom: 1 }, 800, 600);
  const [x, y] = cam.project([0, 0, 12]);
  assert.ok(Math.abs(x - 400) < 1e-6 && Math.abs(y - 300) < 1e-6);
  assert.equal(cam.project([0, 1000, 600]), null); // behind the camera
  assert.ok(cam.segment([0, 0, 0], [0, 1000, 600]) !== null);
});

test('City roofs cover concave footprints in either winding without filling the courtyard', () => {
  const ring = [[0, 0], [8, 0], [8, 6], [6, 6], [6, 2], [2, 2], [2, 6], [0, 6], [0, 0]];
  for (const outline of [ring, ring.slice().reverse()]) {
    const points = roofTriangles(outline);
    let area = 0;
    for (let i = 0; i < points.length; i += 3) {
      const [[x, y], [u, v], [a, b]] = points.slice(i, i + 3);
      const twice = (u - x) * (b - y) - (v - y) * (a - x);
      assert.ok(twice > 0);
      assert.ok(Math.max(y, v, b) <= 2 || Math.max(x, u, a) <= 2 || Math.min(x, u, a) >= 6);
      area += twice / 2;
    }
    assert.equal(area, 32);
  }
  assert.deepEqual(roofTriangles([[1, 1], [2, 1], [3, 1]]), []);
});

test('The WebGL city and 2D paths project to the same pixels throughout the orbit', () => {
  for (const [yaw, pitch, zoom] of [[35, 34, 1], [230, 4, 5], [90, 89, 0.4]]) {
    const cam = makeCamera({ yaw, pitch, zoom }, 810, 520);
    const m = cam.projection;
    for (const [e, n, u] of [[0, 0, 0], [-24, 16, 37], [80, -15, 0], [-150, -110, 90]]) {
      const clip = (i) => e * m[i] + n * m[4 + i] + u * m[8 + i] + m[12 + i];
      const point = cam.project([e, n, u]);
      const w = clip(3);
      assert.equal(clip(2) > -w, point !== null);
      if (!point) continue;
      assert.ok(Math.abs(405 * (1 + clip(0) / w) - point[0]) < 0.001);
      assert.ok(Math.abs(260 * (1 - clip(1) / w) - point[1]) < 0.001);
    }
  }
});

test('route mode: densified routes, the track command and the run along it', () => {
  // Every place's demo route stays inside its grid (radius 250 m around the centre).
  for (const [key, spot] of Object.entries(SKY_SPOTS)) {
    assert.ok(spot.route.length >= 2, key);
    const mLon = 111320 * Math.cos((spot.lat * Math.PI) / 180);
    for (const [lat, lon] of densifyRoute(spot.route, 10)) {
      assert.ok(Math.hypot((lat - spot.lat) * 111320, (lon - spot.lon) * mLon) < 245, key);
    }
  }
  const square = densifyRoute([[35, 139], [35.0009, 139], [35.0009, 139.001]], 2);
  assert.deepEqual(square[0], [35, 139]);
  assert.deepEqual(square[square.length - 1], [35.0009, 139.001]);
  assert.equal(square.length, 1 + 50 + 46); // 100.2 m then 91.2 m at 2 m
  assert.throws(() => densifyRoute([[35, 139]]), /two points/);
  assert.throws(() => densifyRoute([[35, 139], [95, 139]]), /latitude/);

  const job = buildCityTrackCommand({ spot: 'marunouchi', route: SKY_SPOTS.marunouchi.route, start: '2024-07-23T04:00' });
  assert.equal(job.csvName, 'marunouchi_track.csv');
  assert.match(job.csv, /^35\.6818040,139\.7626370\n/);
  assert.equal(job.command.commandLine,
    'gnss city-visibility --nav sky_2024205.nav --city-model city_marunouchi.gml --center 35.6812 139.765 --radius 250 '
    + '--start 2024-07-23T04:00 --hours 1 --track-csv marunouchi_track.csv --track-json marunouchi_track.json --quiet');
  assert.deepEqual(job.command.inputs, ['sky_2024205.nav', 'city_marunouchi.gml', 'marunouchi_track.csv']);
  assert.throws(() => buildCityTrackCommand({ spot: 'marunouchi', route: SKY_SPOTS.marunouchi.route, start: '04:00' }), /start/);
  assert.throws(() => buildCityTrackCommand({ spot: 'nowhere', route: [], start: '2024-07-23T04:00' }), /unknown place/);

  // A run: three points heading east, the middle one indoors.
  const sat = (id, az, el, st, excess = 0) => ({ id, az, el, los: st === 'los', state: st, reflections: st === 'nlos' ? [{ excess_m: excess, at: [0, 0, 0] }] : [] });
  const sky = [{ satellites: [sat('G01', 0, 60, 'los'), sat('G02', 90, 40, 'los'), sat('G03', 180, 40, 'los'), sat('G04', 270, 40, 'nlos', 30), sat('G05', 45, 20, 'los')] }];
  const track = { times: [{}], points: [
    { east_m: 0, north_m: 0, indoor: false, sky },
    { east_m: 3, north_m: 4, indoor: true, sky: [{ satellites: [] }] },
    { east_m: 6, north_m: 8, indoor: false, sky },
  ] };
  const r = routeRun(track);
  assert.deepEqual(r.dist, [0, 5, 10]);
  assert.ok(Math.abs(r.heading[0] - 36.87) < 0.01);
  assert.equal(r.errors[1], null);
  assert.ok(r.errors[0].horizontal > 5);
  assert.equal(r.stats.length, 10);
  assert.equal(r.stats.indoor, 1);
  assert.equal(r.stats.max, r.errors[0].horizontal);
  assert.equal(r.stats.over10, r.errors[0].horizontal > 10 ? 1 : 0);
  assert.equal(routeRun(track, 'E').errors[0], null); // no Galileo: no fix
});

test('attitude viewer: angles to axes', () => {
  const near = (a, b) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-9, `${a} / ${b}`));
  near(bodyAxes(0, 0, 90).forward, [1, 0, 0]); // heading east
  near(bodyAxes(0, 0, 90).right, [0, -1, 0]);
  assert.ok(bodyAxes(0, 5, 30).forward[2] > 0.08); // nose up
  assert.ok(bodyAxes(5, 0, 30).right[2] < -0.08); // right side down
  const { forward: f, right: r, up: u } = bodyAxes(7, -4, 211);
  near([r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]], u); // up = right x forward
  assert.deepEqual(between([0, 1, 3], 2), [1, 2, 0.5]);
});

test('attitude viewer: CSV without steps at north, gaps held', () => {
  const head = 'gps_week,tow,roll_deg,pitch_deg,yaw_deg,roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg';
  const csv = `${head}\n2324,100,0,0,179,1,1,2\n2324,101,1,2,-179,1,1,2\n2324,111,3,2,-170,1,1,2\n`;
  assert.equal(isAttitudeCsv(csv), true);
  assert.equal(isAttitudeCsv(SPP_POS), false);
  const drive = buildDrive(parseAttitudeCsv('a.csv', csv), null);
  assert.equal(drive.at(drive.start + 0.5).yaw, 180);
  assert.equal(drive.attitude.mountPitch, null);
  assert.equal(drive.at(drive.start + 0.5).speed, null);
  assert.equal(drive.at(drive.start + 6).gap, true);
  assert.equal(drive.at(drive.start + 6).roll, 1);
  assert.throws(() => parseAttitudeCsv('a.csv', `${head}\n`), /no attitude epochs/);
  assert.throws(() => buildDrive(parseAttitudeCsv('a.csv', csv), parseSolution('b.pos', SPP_POS)), /overlap/);
});

test('attitude viewer: the bundled drive', () => {
  const file = (name) => fixture(`tests/fixtures/attitude_view/tokyo_run1.${name}`).toString();
  const solution = parseSolution('tokyo_run1.pos', file('pos'));
  const drive = buildDrive(parseAttitudeCsv('tokyo_run1.att.csv', file('att.csv')), solution);
  assert.equal(drive.end - drive.start, 68);
  assert.equal(drive.roads.length, 1);
  // the mounting pitch comes from the file; the guess from the drawn road is close to it
  assert.deepEqual(drive.attitude.mountPitch, { value: 2.6199, sigma: 0.0681, known: true });
  assert.equal(drive.mount.pitch, 2.6199);
  const early = file('att.csv').replaceAll(/,0\.0\d+$/gm, ',0.9'); // hardly driven yet
  const guess = buildDrive(parseAttitudeCsv('a.csv', early), solution);
  assert.equal(guess.attitude.mountPitch.known, false);
  assert.ok(Math.abs(guess.mount.pitch - 2.6) < 0.5 && Math.abs(guess.mount.pitch - 2.6199) > 1e-3, JSON.stringify(guess.mount));
  assert.ok(Math.abs(drive.mount.roll + 0.6) < 0.3, JSON.stringify(drive.mount));
  for (let s = 5; s < 68; s += 3) {
    const [a, b] = [drive.at(drive.start + s - 0.5), drive.at(drive.start + s + 0.5)];
    const course = Math.atan2(b.place[0] - a.place[0], b.place[1] - a.place[1]) * 180 / Math.PI;
    if (a.speed > 10) assert.ok(Math.abs(((a.yaw + b.yaw) / 2 - course + 540) % 360 - 180) < 12, `heading and course at ${s} s`);
  }
});

test('attitude viewer: results laid over each other', () => {
  const file = (name) => ({ name, text: fixture(`tests/fixtures/attitude_view/${name}`).toString() });
  const names = ['outage_reference', 'outage_plain', 'outage_preset'];
  // positions in another order than the attitudes: paired by name
  const results = pairFiles([...names.map((n) => file(`${n}.att.csv`)), ...[...names].reverse().map((n) => file(`${n}.pos`))]);
  assert.deepEqual(results.map((r) => r.positions.name), names.map((n) => `${n}.pos`));
  assert.equal(pairFiles([file('outage_plain.att.csv')])[0].positions, null);
  let frame = null;
  const drives = results.map(({ attitude, positions }) => {
    const d = buildDrive(parseAttitudeCsv(attitude.name, attitude.text), parseSolution(positions.name, positions.text), frame);
    frame ||= d.frame;
    return d;
  });
  const [base, plain, preset] = drives;
  const late = base.start + 40; // 55 s into the outage
  assert.ok(difference(base, plain, late).distance > 300);
  assert.ok(difference(base, preset, late).distance < 8);
  assert.ok(difference(base, plain, late).pitch > 3);
  assert.equal(difference(base, base, late).distance, 0);
  assert.equal(difference(base, plain, base.end + 1), null);
  const place = base.at(late).place;
  assert.ok(Math.abs(base.roadNear(place).height - place[2]) < 0.05);
});

test('app to attitude viewer: vehicle presets, attitude CSV, options file', () => {
  const opts = {
    mode: 'rtk-imu', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', imu: 'imu.csv',
    leverArm: ['0.31', '0', '0.55'], tightCoupling: true, attitude: true, attitudeErrors: true, mountingPitch: true, outageOutput: true, preset: 'vehicle-attitude',
  };
  const cmd = buildPostCommand(opts);
  // --navi776-tc after the preset would undo a part of it
  assert.equal(cmd.commandLine, 'gnss fuse --rover rover.obs --base base.obs --nav base.nav --imu imu.csv --out rover_fused.pos '
    + '--rtk-pos-out rover_fused_rtk.pos --lever-arm 0.31,0,0.55 --preset vehicle-attitude --attitude-csv rover_fused.att.csv '
    + '--attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1 --attitude-mounting-pitch --outage-output 0.2');
  assert.ok(cmd.outputs.includes('rover_fused.att.csv'));
  const toml = exportOptionsToml(opts);
  assert.doesNotMatch(toml, /navi776_tc|attitude_csv/);
  const back = importOptionsToml(toml);
  assert.equal(back.fields.preset, 'vehicle-attitude');
  assert.equal(back.fields.outageOutput, true);
  assert.equal(back.fields.attitudeErrors, true);
  assert.equal(back.fields.mountingPitch, true);
  assert.equal(importOptionsToml(exportOptionsToml({ ...opts, mountingPitch: false })).fields.mountingPitch, false);
  assert.equal(back.extra, '');
  // without a vehicle preset the yaw sigma needs its option too; without the CSV there is nothing to widen
  const plain = { ...opts, preset: '' };
  assert.match(buildPostCommand(plain).commandLine, /--attitude-yaw-sigma-scaling --attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1/);
  assert.equal(importOptionsToml(exportOptionsToml(plain)).fields.attitudeErrors, true);
  assert.equal(importOptionsToml(exportOptionsToml(plain)).extra, '');
  assert.doesNotMatch(buildPostCommand({ ...opts, attitude: false }).commandLine, /sigma|mounting/);
  assert.doesNotMatch(buildPostCommand({ ...opts, attitudeErrors: false }).commandLine, /sigma/);
  // another floor than the form's stays as it is
  const other = importOptionsToml(toml.replace('[0.5, 0.5, 1]', '[0.2, 0.2, 0.4]'));
  assert.equal(other.fields.attitudeErrors, false);
  assert.match(other.extra, /--attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0\.2,0\.2,0\.4/);
  // another interval than the form's stays as it is; the presets mean nothing to gnss solve
  assert.match(importOptionsToml('[gnss_fuse]\noutage_output = 0.5\n').extra, /--outage-output 0.5/);
  assert.match(importOptionsToml('[gnss_solve]\npreset = "vehicle-attitude"\n').extra, /--preset vehicle-attitude/);
  assert.equal(sniffKind('x.csv', fixture('tests/fixtures/attitude_view/tokyo_run1.att.csv').subarray(0, 200)), 'att');
  assert.equal(positionsOf('rover_fused.att.csv'), 'rover_fused.pos');
  assert.throws(() => buildPostCommand({ ...opts, base: 'rover.obs' }), /same file/);
});

test('attitude viewer: own files start where the car moves and the heading is known', () => {
  const rows = Array.from({ length: 200 }, (_, i) => {
    const sigma = i < 60 ? 180 : 0.5; // heading latched at 60 s
    return `2324,${1000 + i},0,0,90,1,1,${sigma}`;
  });
  const drive = buildDrive(parseAttitudeCsv('a.csv', `gps_week,tow,roll_deg,pitch_deg,yaw_deg,roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg\n${rows.join('\n')}\n`), null);
  assert.equal(drive.underway() - drive.start, 60);
});

test('films: MP4 index, frames coded out of order, room for the cars', () => {
  const frames = [0, 3, 1, 2]; // the order of an encoder with B-frames
  const chunks = frames.map((k, i) => ({ data: new Uint8Array(10 + i).fill(k), timestamp: Math.round((k * 1e6) / 30), key: k === 0 }));
  const file = Buffer.concat(mp4File({ chunks, config: { codec: 'avc1.640028', description: Uint8Array.of(1, 100, 0, 40) }, width: 1920, height: 1080, fps: 30 }).map((p) => Buffer.from(p)));
  const field = (name, k) => file.readUInt32BE(file.indexOf(name) + 8 + 4 * k); // k-th number after version and flags
  assert.equal(file.toString('latin1', 4, 8), 'ftyp');
  const mdat = file.indexOf('mdat');
  assert.equal(file.readUInt32BE(mdat - 4), 8 + 10 + 11 + 12 + 13);
  assert.equal(mdat + 4 + 46, file.length);
  assert.equal(field('stco', 1), mdat + 4);
  assert.deepEqual([field('stts', 1), field('stts', 2)], [4, 3000]);
  assert.deepEqual([0, 1, 2, 3].map((k) => field('stsz', 2 + k)), [10, 11, 12, 13]);
  // shown at 0, 3, 1, 2 frames, all one frame later, which the edit list takes back
  const offsets = [0, 1, 2, 3].map((k) => field('ctts', 2 + 2 * k));
  assert.deepEqual(offsets.map((o, i) => (o + i * 3000) / 3000 - 1), frames);
  assert.equal(field('elst', 2), 3000);
  const inOrder = mp4File({ chunks: chunks.map((c, i) => ({ ...c, timestamp: Math.round((i * 1e6) / 30) })), config: { codec: 'vp09.00.40.08' }, width: 2, height: 2, fps: 30 });
  assert.ok(!Buffer.concat(inOrder.map((p) => Buffer.from(p))).includes('ctts'));
  const apart = { rows: [1, 2], note: '' };
  assert.equal(writtenOver([1920, 1080], null).right, 0);
  assert.ok(writtenOver([1920, 1080], apart).right > 600 && writtenOver([1080, 1920], apart).top > 200);
});

test('antennas page: rotation and lost satellites', () => {
  const near = (a, b) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-12, `${a} against ${b}`));
  near(search.apply(search.rotation(0, 0, 90), [1, 0, 0]), [1, 0, 0]); // heading 90: nose to the east
  near(search.apply(search.rotation(0, 0, 0), [0, 1, 0]), [-1, 0, 0]); // left is west
  assert.ok(search.apply(search.rotation(20, 0, 0), [0, -1, 0])[2] < -0.3, '+ roll: right side down');
  assert.ok(search.apply(search.rotation(0, 20, 0), [1, 0, 0])[2] > 0.3, '+ pitch: nose up');
  assert.ok(Math.abs(search.angleBetween(search.rotation(0, 0, 10), search.rotation(0, 0, 10.01)) - 0.01) < 1e-6);
  const up = search.rotation(0, 0, 0); const east = search.rotation(-60, 0, 0); // tilted with the left side, west, down
  assert.equal(search.SATELLITES.filter((s) => search.received(up, s.dir)).length, 10);
  assert.ok(search.SATELLITES.filter((s) => search.received(east, s.dir)).length < 10);
});

test('antennas page: the attitudes that fit', () => {
  const places = search.square(0.4);
  const run = (R, sats, sigma, draw = 1, opts = {}) => search.search(search.measure(R, places, sats, search.errorDraw(draw), sigma), sats, places, search.tolerance(sigma), opts).fits;
  const R = search.rotation(-35, 15, 300); // where the page opens
  assert.deepEqual([3, 4, 5].map((n) => run(R, [0, 1, 2, 3, 4].slice(0, n), 0.0025).length), [8, 2, 1]);
  assert.ok(search.angleBetween(run(R, [0, 1, 2, 3, 4], 0.0025)[0].R, R) < 3);
  assert.ok(search.angleBetween(run(R, [0, 1, 2, 3, 4], 0)[0].R, R) < 1e-3, 'without errors the answer is the attitude itself');
  // the number does not depend on how many beginnings are refined, and every fit is one
  for (const n of [3, 4]) {
    const sats = [0, 1, 2, 3].slice(0, n);
    const [some, all] = [run(R, sats, 0.0025), run(R, sats, 0.0025, 1, { refine: 30000 })];
    assert.equal(some.length, all.length);
    for (const f of some) { assert.ok(f.rms < search.tolerance(0.0025) && f.R[8] > 0); assert.ok(all.some((g) => search.angleBetween(f.R, g.R) < 0.01)); }
  }
  assert.ok(run(R, [0, 1], 0.0025).length > 50, 'two satellites leave a curve of attitudes');
  assert.deepEqual(run(R, [0], 0.0025), []);
});

test('drone page: the command of gnss multi-antenna', () => {
  const cmd = buildMultiAntennaCommand({ ...DRONE_SAMPLE, imu: 'drone_imu.csv', rest: '1.5' });
  assert.equal(cmd.commandLine, 'gnss multi-antenna --nav signal_sim.nav --obs drone_ant1.obs --antenna 0.2,0.2,0 --obs drone_ant2.obs --antenna 0.2,-0.2,0'
    + ' --obs drone_ant3.obs --antenna -0.2,-0.2,0 --obs drone_ant4.obs --antenna -0.2,0.2,0 --imu drone_imu.csv --rest 1.5 --out attitude.csv');
  assert.deepEqual(cmd.outputs, ['attitude.csv']);
  const two = DRONE_SAMPLE.antennas.slice(0, 2);
  assert.throws(() => buildMultiAntennaCommand({ nav: 'n', antennas: two }), /three antennas/);
  assert.equal(buildMultiAntennaCommand({ nav: 'n', antennas: two, imu: 'i.csv' }).args.filter((a) => a === '--antenna').length, 2);
  const twice = [...two, { obs: two[0].obs, place: [0, 0, 0] }];
  assert.throws(() => buildMultiAntennaCommand({ nav: 'n', antennas: twice }), /same observation file/);
  assert.throws(() => buildMultiAntennaCommand({ nav: 'n', antennas: [...two, { obs: 'c.obs', place: [0.2, 0.2, 0] }] }), /same place/);
  assert.throws(() => buildMultiAntennaCommand({ nav: 'n', antennas: [...two, { obs: 'c.obs', place: [0, '', 0] }] }), /three numbers/);
});

test('echo page: leaving out reflections', () => {
  const cmd = buildMultiAntennaCommand({ ...CITY_SAMPLE, imu: 'city_imu.csv', reflections: 'drop', left: 'left_out.csv' });
  assert.match(cmd.commandLine, /--imu city_imu\.csv --reflections drop --reflections-out left_out\.csv --out attitude\.csv$/);
  assert.deepEqual([...cmd.outputs].sort(), ['attitude.csv', 'left_out.csv']);
  assert.doesNotMatch(buildMultiAntennaCommand({ ...CITY_SAMPLE, imu: 'i.csv', reflections: 'keep' }).commandLine, /reflections/);
  assert.throws(() => buildMultiAntennaCommand({ ...CITY_SAMPLE, reflections: 'drop' }), /needs an IMU/);
  const left = parseLeft('tow,satellite\n187202.100,G29\n187202.200,G29\n187202.100,E34\n', 187199.5);
  assert.deepEqual([...left].map(([k, v]) => [k, [...v]]), [['G29', [26, 27]], ['E34', [26]]]);
  const scene = JSON.parse(readFileSync(new URL('../../tests/fixtures/multi_antenna_city/scene.json', import.meta.url), 'utf8'));
  assert.equal(scene.p.length, scene.R.length); assert.deepEqual(Object.keys(scene.ways), Object.keys(scene.sats)); assert.ok(Object.values(scene.ways).every((w) => w.length === 341));
});

test('drone page: the warning about the IMU', () => {
  assert.equal(imuWarning('396 epochs\nWarning: the IMU does not fit the antennas, seen at TOW 187212.0: vibration that\n'), 187212);
  assert.equal(imuWarning('396 epochs of 4 antennas: attitude at 379'), null);
});

test('live page: rows as they arrive', () => {
  const columns = ['tow', 'roll_deg', 'pitch_deg', 'heading_deg', 'satellites', 'antennas', 'latency_ms', 'epoch_age_s'];
  const flight = new LiveFlight({ keep: 2 }); flight.begin(columns);
  assert.equal(flight.time(5), null);
  // 50 rows a second, every fifth 60 ms late; the page's clock is 90 s behind the data's
  for (let k = 0; k <= 400; k += 1) assert.equal(flight.add([100 + k / 50, 1, 2, (350 + k / 10) % 360, 8, 4, 0.2, 0], 10 + k / 50 + (k % 5 ? 0 : 0.06)), true);
  assert.equal(flight.add([107, 1, 2, 3, 8, 4, 0.2, 0], 18), false); // older than the last
  assert.ok(flight.t[0] >= 105 && flight.n >= 100 && flight.roll.length === flight.n);
  assert.ok(Math.abs(flight.step - 0.02) < 1e-9);
  assert.ok(flight.heading.at(-1) > 360, 'no step at north');
  let shown; for (let k = 0; k < 200; k += 1) shown = flight.time(18, 0.02); // stays behind by the late rows and one step
  assert.ok(Math.abs(shown - (108 - 0.09)) < 0.005, String(shown));
  assert.ok(Math.abs(attitudeAt(flight, shown).heading - (350 + 5 * (shown - 100)) % 360) < 1e-6);
  assert.equal(flight.rowAt(shown).antennas, 4);
  assert.equal(attitudeAt(flight, flight.time(19)), null, 'no rows any more: no attitude');
  flight.begin(columns); assert.equal(flight.n, 0);
  assert.equal(quantile([5, 1, 3, 2, 4], 0.5), 3);
});

test('live page: what is wrong with the connections', () => {
  const satellites = (n, cn0 = 42, state = 'used') => Array.from({ length: n }, (_, i) => [`G${10 + i}`, cn0 + (i % 3), 40, state]);
  const antenna = (more = {}) => ({ silent_s: 0.1, measured: true, apart: false, satellites: satellites(8), ...more });
  const line = (changed = {}, more = {}) => ({ tow: 1, epochs: 10, solved: 10, fixed: 10, orders: [], without: -1, antennas: [0, 1, 2, 3].map((i) => antenna(changed[i])), ...more });
  const keys = (l) => judge(l).findings.map((f) => `${f.key}${f.n ?? ''}`);
  const none = { solved: 0, fixed: 0 };
  assert.deepEqual([judge(line()).ready, keys(line())], [true, []]);
  assert.deepEqual(keys(line({ 1: { silent_s: null, measured: false, satellites: [] } })), ['nothing2']);
  assert.deepEqual(keys(line({ 1: { silent_s: 7, satellites: [] } })), ['silent2']);
  assert.deepEqual(keys(line({ 2: { measured: false, satellites: [] } })), ['noMeasurements3']);
  assert.deepEqual(keys(line({ 0: { satellites: satellites(3) } })), ['fewSatellites1']);
  assert.deepEqual(keys(line({ 0: { apart: true } })), ['apart1']);
  assert.deepEqual(keys(line({ 3: { satellites: satellites(8, 34) } })), ['weak4']);
  assert.deepEqual(keys(line({ 3: { satellites: satellites(8, 39) } })), []);
  const waiting = line(Object.fromEntries([0, 1, 2, 3].map((i) => [i, { satellites: satellites(8, 42, 'no_orbit') }])), none);
  assert.deepEqual([keys(waiting), judge(waiting).antennas[0].state, judge(waiting).findings[0].level], [['orbits'], 'wait', 'wait']);
  const swapped = judge(line({}, { ...none, orders: [[1, 0, 2, 3]] }));
  assert.deepEqual([swapped.findings[0].pairs, swapped.antennas.map((a) => a.state)], [[[1, 2]], ['bad', 'bad', 'good', 'good']]);
  assert.deepEqual(judge(line({}, { ...none, orders: [[1, 0, 2, 3], [0, 1, 3, 2]] })).findings[0].pairs, [[1, 2], [3, 4]]);
  assert.deepEqual(judge(line({}, { ...none, orders: [[2, 0, 1, 3]] })).findings[0].moved, [[1, 3], [2, 1], [3, 2]]);
  assert.deepEqual(keys(line({}, { ...none, without: 2 })), ['oddOne3']);
  assert.deepEqual([keys(line({}, none)), keys(line({}, { fixed: 2 }))], [['noFit'], ['rarely']]);
  assert.deepEqual([null, true, false].map((fits) => keys(line({}, { imu_fits: fits }))), [[], [], ['imuMisfit']]);
});

test('live page: how much of the sky an antenna map would know', () => {
  const header = readFileSync(new URL('../../include/libgnss++/fusion/antenna_phase_map.hpp', import.meta.url), 'utf8');
  assert.deepEqual(RINGS, header.match(/kCells\{([^}]*)\}/)[1].split(',').map(Number));
  assert.equal(cellOutlines().length, 92);
  const sky = (full) => RINGS.map((n, ring) => (full.includes(ring) ? '1' : '0').repeat(n)).join('');
  const of = (...skies) => coverage({ antennas: skies.map((seen) => ({ seen })) });
  assert.deepEqual([of(sky([])), of(sky([]), sky([])).state, of(sky([]), sky([])).advice], [null, 'wait', 'turn']); // one antenna has no map
  assert.deepEqual([of(sky([2, 3]), sky([1, 2, 3])).advice, of(sky([2, 3]), sky([1, 2, 3])).state], ['tilt', 'wait']);
  const enough = of(sky([0, 1, 2, 3]), sky([0, 1, 2, 3, 4, 5])); assert.deepEqual([enough.state, enough.advice], ['good', null]); assert.ok(Math.abs(enough.share - 80 / 92) < 1e-12);
  assert.equal(coverage({ antennas: [{}, {}] }), null); // of an older version
});

test('drone page: rotors that shake the IMU', () => {
  // At rest for 3 s, then hovering for 27 s.
  const header = 'GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)';
  const calm = `${header}\n${Array.from({ length: 6000 }, (_, i) => `${(1000 + i / 200).toFixed(4)},2324,0.000000,0.000000,9.806650,0.000000,0.000000,0.000000`).join('\n')}\n`;
  const shaker = rotorShake(calm); assert.equal(shaker.shaken(0, false), calm);
  const column = (csv, k, from, to) => csv.trim().split('\n').slice(1 + from, 1 + to).map((l) => Number(l.split(',')[k])), spread = (a) => { const m = a.reduce((x, y) => x + y) / a.length; return Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / a.length); };
  const [moments, means] = [shaker.shaken(30, false), shaker.shaken(30, true)];
  assert.equal(moments.split('\n')[0], header); assert.equal(moments.split('\n')[1], calm.split('\n')[1], 'still at rest');
  assert.ok(Math.abs(Math.max(...[2, 3, 4].map((k) => spread(column(moments, k, 1000, 5800)))) - 30) < 3);
  assert.ok(spread(column(means, 5, 1000, 5800)) < 0.3 * spread(column(moments, 5, 1000, 5800)), 'the mean between the samples hides most of it');
  assert.equal(rotorShake(calm).shaken(30, false), moments);
  const cmd = (more) => buildMultiAntennaCommand({ ...DRONE_SAMPLE, imu: 'drone_imu.csv', ...more });
  assert.match(cmd({ imuCheck: true }).commandLine, /--imu drone_imu\.csv --imu-check on --out/); assert.doesNotMatch(cmd({}).commandLine, /imu-check/);
  assert.throws(() => cmd({ imuCheck: true, imu: null }), /doubting the IMU/);
});

test('drone page: reading the result and scoring it', () => {
  const head = 'tow,roll_deg,pitch_deg,heading_deg,roll_sigma_deg,pitch_sigma_deg,heading_sigma_deg,fixed,satellites,margin\n';
  const flight = parseFlight('a.csv', `${head}10,1,2,359,0.1,0.2,0.3,1,8,99\n10.1,3,2,1,0.1,0.2,0.3,1,7,99\n10.2,3,2,2,0.1,0.2,0.3,0,7,99\n12,3,2,2,0.1,0.2,0.3,1,7,99\n`);
  assert.deepEqual([...flight.heading], [359, 361, 362, 362]);
  const mid = attitudeAt(flight, 10.05);
  assert.ok(Math.abs(mid.roll - 2) < 1e-6 && Math.min(mid.heading, 360 - mid.heading) < 1e-6);
  assert.equal(attitudeAt(flight, 11), null); // nothing between two epochs 1.8 s apart
  assert.equal(attitudeAt(flight, 9.5), null);
  assert.equal(attitudeAt(flight, 12.03).satellites, 7);
  assert.throws(() => parseFlight('b.csv', 'gps_week,tow,roll_deg\n'), /not an attitude CSV/);
  const truth = parseFlight('truth.csv', readFileSync(new URL('../../tests/fixtures/multi_antenna_flight/truth.csv', import.meta.url), 'utf8'));
  assert.equal(truth.n, 401);
  assert.equal(attitudeErrors(truth, truth).max, 0);
  const off = { ...truth, heading: truth.heading.map((h) => h + 2) };
  const errors = attitudeErrors(off, truth);
  assert.ok(Math.abs(errors.p95 - 2) < 1e-6 && errors.t[0] === truth.t[0] + 5);
});

test('drone page: kinds of files and the change of heading', () => {
  const line = (type) => `     3.04           ${type}                   M                   RINEX VERSION / TYPE\n`;
  assert.equal(kindOf(line('OBSERVATION DATA')), 'obs');
  assert.equal(kindOf(line('NAVIGATION DATA')), 'nav');
  assert.equal(kindOf('tow,acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z\n1,2'), 'imu');
  assert.equal(kindOf(readFileSync(new URL('../../tests/fixtures/multi_antenna_flight/imu.csv', import.meta.url), 'utf8').slice(0, 2000)), 'imu');
  assert.equal(kindOf(readFileSync(new URL('../../tests/fixtures/multi_antenna_turntable/igs.nav', import.meta.url), 'utf8').slice(0, 2000)), 'nav');
  assert.equal(kindOf('hello'), null);
  const rows = Array.from({ length: 41 }, (_, i) => `${i},0,0,${(300 + (i < 10 ? 0 : i > 30 ? 90 : (i - 10) * 4.5)) % 360}`);
  assert.equal(headingChange(parseFlight('a.csv', `tow,roll_deg,pitch_deg,heading_deg\n${rows.join('\n')}\n`)), 90);
});

// ---------------------------------------------------------------- IMU check
test('IMU check: the same verdicts and numbers as gnss imu-check', async () => {
  const dir = mkdtempSync(join(tmpdir(), 'imu-'));
  const read = (path) => readFileSync(join(ROOT, 'tests/fixtures', path), 'utf8');
  const [moments, means] = ['moments', 'means'].map((name) => read(`imu_check/${name}.csv`));
  const edit = (csv, change) => {
    const [head, ...rows] = csv.trim().split('\n');
    return `${[head, ...rows.map((row, i) => change(row.split(',').map(Number), i)).filter(Boolean).map((row) => row.join(','))].join('\n')}\n`;
  };
  const add = (k, what) => (row, i) => { row[k] += what(row, i); return row; };
  const cases = {
    moments: [moments, { tied: true }, 'good good good good bad'],
    means: [means, { tied: true }, 'good good good good good'],
    flight: [read('multi_antenna_flight/imu.csv'), {}, 'good good good unknown unknown'],
    drive: [read('realtime_stress/imu.csv'), {}],
    named: [means, { tied: true, motors: [10, 30.2] }],
    shifted: [edit(means, add(6, (row, i) => (i > 800 && i < 8800 ? 1 : 0))), { tied: true }, 'good good good care good'],
    gaps: [edit(means, (row, i) => (i % 700 > 30 || i < 2000 ? row : null)), { tied: true }, 'bad good good good good'],
    swapped: [edit(means, add(0, (row, i) => (i === 500 ? 0.0071 : 0))), { tied: true }, 'bad good good good good'],
    jitter: [edit(means, add(0, (row, i) => ((i * 7919) % 97) / 40000)), {}, 'care good good unknown unknown'],
    clipped: [edit(moments, (row) => { row[4] = Math.min(row[4], 18); return row; }), { tied: true }],
    inG: [edit(means, (row) => row.map((v, k) => (k > 1 && k < 5 ? v / 9.80665 : v))), {}, 'good bad'],
    leaning: [edit(means, (row) => [row[0], row[1], row[4], row[3], row[2], ...row.slice(5)]), {}],
    noMotors: [edit(means, (row, i) => (i < 780 ? row : null)), {}],
    short: [edit(means, (row, i) => (i < 400 ? row : null)), {}, 'good unknown'],
  };
  for (const [name, [csv, options, expected]] of Object.entries(cases)) {
    const result = checkImu(await readImu(new Blob([csv])), options);
    const [input, out] = [join(dir, 'imu.csv'), join(dir, 'out.json')];
    writeFileSync(input, csv);
    const args = ['--imu', input, '--json', out, ...(options.tied ? ['--tied'] : []), ...(options.motors ? ['--motors', options.motors.join(',')] : [])];
    spawnSync('python3', [join(ROOT, 'apps/commands/diagnostics/gnss_imu_check.py'), ...args]);
    const python = JSON.parse(readFileSync(out, 'utf8')).items;
    rmSync(out);
    assert.deepEqual(result.items.map((x) => [x.name, x.verdict]), python.map((x) => [x.name, x.verdict]), name);
    if (expected) assert.equal(result.items.map((x) => x.verdict).join(' '), expected, name);
    for (const [i, point] of python.entries()) {
      for (const [key, value] of Object.entries(point.values)) {
        assert.ok(Math.abs(result.items[i].values[key] - value) < 2e-4, `${name} ${point.name} ${key}: ${result.items[i].values[key]} ${value}`);
      }
    }
  }
});

test('IMU check: files that cannot be read say why', async () => {
  const head = 'tow,ax,ay,az,gx,gy,gz\n'.replace(/g/g, 'w');
  for (const [text, key, vars] of [['', 'column', { what: 'time' }], ['time,ax,ay\n1,2,3\n', 'column', { what: 'az' }], [`${head}1,0,0,9.8,0,0,0\n`, 'few', {}], [`${head}1,0,0,,0,0,0\n`, 'numbers', { line: 2 }]]) {
    await assert.rejects(readImu(new Blob([text])), (error) => { assert.deepEqual([error.key, error.vars], [key, vars]); return true; });
  }
});
