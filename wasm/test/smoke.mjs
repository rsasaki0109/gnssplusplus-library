#!/usr/bin/env node
// Runs the browser app's demo pipeline against the WebAssembly build in Node,
// through the same engine and command builders the web GUI uses:
//
//   node wasm/test/smoke.mjs build-wasm/wasm/dist [--samples <samples dir>]
//
// RTCM3 -> RINEX (gnss_convert), RINEX info, visibility (gnss_visibility),
// kinematic RTK (gnss_solve), SPP and static PPP on the repository fixtures,
// with accuracy checks against the fixture reference trajectory, and the
// urban canyon demo (gnss_signal_sim -> gnss_signal_rx -> SPP / map-aided), the
// street-level visibility map (gnss_city_visibility over PLATEAU buildings), the
// radio propagation page (ray-traced paths, then GPS I/Q through the same
// buildings -> receiver -> SPP / 3D-map-aided SPP), the attitude of a drone from
// four antennas (gnss_multi_antenna), the signal simulator page
// (a drive through the buildings -> reacquiring receiver -> SPP) and
// the GPS spoofing demo (spoofed I/Q -> receiver checks -> SPP). With
// --samples, also PPP with Galileo HAS (IDD and E6-B pages), MADOCA-PPP and
// CLAS corrections on public samples (PPP_SAMPLES below), checked against
// the native gnss ppp results of the same commands.

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { basename, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

import { runTool } from '../../web/js/engine.js';
import {
  buildCanyonCommands, buildCityTrackCommand, buildCityVisibilityCommand, buildConvertCommand, buildInfoCommand, buildPostCommand,
  buildMultiAntennaCommand, buildPropagationCommands, buildSimulatorCommands, buildSpoofCityCommands, buildSpoofCommands, buildVisibilityCommand, CANYON_SCENE, SKY_SPOTS, SPOOF_TARGETS,
  spoofSceneAt, spoofSceneInCity,
} from '../../web/js/commands.js';
import { DRONE_SAMPLE, errorSummary as attitudeErrors, parseFlight, headingChange, TURN_SAMPLE } from '../../web/js/flight_data.js';
import { nlosError, satellitesFor } from '../../web/js/propview.js';
import { parseCityGrid, parseCityPoint } from '../../web/js/skymap.js';
import { compareTracks, parseTruthCsv } from '../../web/js/simulatorview.js';
import { canyonErrors, rms2d } from '../../web/js/canyon.js';
import { parseSolution, parseVisibilityCsv, Q } from '../../web/js/formats.js';
import { errorSummary, isFixQuality, referenceErrors } from '../../web/js/analysis.js';
import { exportOptionsToml } from '../../web/js/options.js';
import { ecefToLlh, enuFrame } from '../../web/js/geo.js';

const ROOT = fileURLToPath(new URL('../../', import.meta.url));

const FIXTURES = {
  'rover.rtcm': 'tests/fixtures/realtime_stress/rover.rtcm',
  'base.rtcm': 'tests/fixtures/realtime_stress/base.rtcm',
  'reference.csv': 'tests/fixtures/realtime_stress/reference.csv',
  'imu.csv': 'tests/fixtures/realtime_stress/imu.csv',
  'synthetic_ppp.obs': 'demo/fixtures/synthetic_ppp.obs',
  'synthetic_ppp.sp3': 'demo/fixtures/synthetic_ppp.sp3',
  'synthetic_ppp.clk': 'demo/fixtures/synthetic_ppp.clk',
  'signal_sim.nav': 'tests/fixtures/signal_sim/base.nav',
  'sky_2024205.nav': 'tests/fixtures/sky_forecast/brdc_2024205_thin.nav',
  ...Object.fromEntries(['ant1.obs', 'ant2.obs', 'ant3.obs', 'ant4.obs', 'imu.csv', 'truth.csv']
    .map((name) => [`drone_${name}`, `tests/fixtures/multi_antenna_flight/${name}`])),
  ...Object.fromEntries(['ant1.obs', 'ant2.obs', 'ant3.obs', 'ant4.obs', 'ant5.obs', 'igs.nav']
    .map((name) => [`turntable_${name}`, `tests/fixtures/multi_antenna_turntable/${name}`])),
  'city_marunouchi.gml': 'tests/fixtures/plateau/marunouchi_lod1.gml',
  'city_midtown.gml': 'tests/fixtures/osm/midtown_lod1.gml',
};

// Public PPP correction samples, relative to the --samples directory:
// MADOCALIB 0089f7dc (the CI MADOCA matrix pin; IGS station MIZU, 2025-04-01
// 00:00-01:00), CLASLIB 4320e844 (2019-08-27) and hirokawa/cssrlib-data
// ec1dfa2c (Galileo HAS: OBE4 IDD hour 2023-08-17, the has-idd-ppp lane;
// Kamakura hour 2025-02-15 with the receiver's own RINEX 4 NAV: HAS E6-B pages
// and BeiDou PPP-B2b messages). The Docs workflow checks out exactly these
// files.
export const PPP_SAMPLES = {
  madocalib: [
    'sample_data/data/rinex/MIZU00JPN_R_20250910000_01D_30S_MO.rnx',
    'sample_data/data/rinex/BRDM00DLR_S_20250910000_01D_MN.rnx',
    'sample_data/data/igs20.atx',
    'sample_data/data/l6_is-qzss-mdc-004/2025/091/2025091A.204.l6',
    'sample_data/data/l6_is-qzss-mdc-004/2025/091/2025091A.206.l6',
    'sample_data/data/l6/2025/091/2025091A.200.l6',
    'sample_data/data/l6/2025/091/2025091A.201.l6',
  ],
  claslib: ['data/0627239Q.obs', 'data/sept_2019239.nav', 'data/2019239Q.l6'],
  'cssrlib-data': [
    'data/doy2023-229/OBE42023229c.obs',
    'data/doy2023-229/OBE42023229c.nav',
    'data/doy2023-229/idd2023229c.rtc',
    'data/doy2025-046/046r_rnx.obs',
    'data/doy2025-046/046r_rnx.nav',
    'data/doy2025-046/046r_gale6.txt',
    'data/doy2025-046/046r_bdsb2b.txt',
  ],
};

/**
 * factoryFor(tool) -> Emscripten module factory. Exported so the pipeline can
 * also be driven by another backend (e.g. a native shim during development).
 * options.samples: directory holding the PPP_SAMPLES trees (madocalib/, claslib/, cssrlib-data/).
 */
export async function runSmoke(factoryFor, log = console.log, options = {}) {
  const files = new Map(Object.entries(FIXTURES).map(([name, path]) => [name, readFileSync(join(ROOT, path))]));
  const text = (name) => new TextDecoder().decode(files.get(name));

  async function run(cmd, { okCodes = [0] } = {}) {
    const stdout = [];
    const stderr = [];
    const result = await runTool(await factoryFor(cmd.tool), {
      args: cmd.args,
      inputs: cmd.inputs.map((name) => ({ name, data: files.get(name) })),
      onStdout: (line) => stdout.push(line),
      onStderr: (line) => stderr.push(line),
    });
    // Emscripten's Node quit handler records the tool's exit status here.
    process.exitCode = 0;
    log(`$ ${cmd.commandLine}  -> exit ${result.exitCode}, ${result.elapsedMs.toFixed(0)} ms`);
    assert.ok(okCodes.includes(result.exitCode), `${cmd.commandLine}\n${[...stdout, ...stderr].join('\n')}`);
    for (const out of result.outputs) files.set(out.name, out.data);
    for (const name of cmd.outputs) assert.ok(files.has(name), `${cmd.tool} did not write ${name}`);
    return { ...result, stdout: stdout.join('\n') };
  }

  const rover = await run(buildConvertCommand({
    input: 'rover.rtcm', format: 'rtcm', gpsWeek: 2324, obsOut: 'rover.obs', quiet: true,
  }));
  assert.match(rover.stdout, /exported_obs_epochs=201\b/);
  await run(buildConvertCommand({
    input: 'base.rtcm', format: 'rtcm', gpsWeek: 2324, obsOut: 'base.obs', navOut: 'base.nav', quiet: true,
  }));
  // The 1005 ARP becomes the base header position (no --base-ecef needed).
  assert.match(text('base.obs'), /-3961905\.0275\s+3348993\.7526\s+3698211\.7831\s+APPROX POSITION XYZ/);

  const info = await run(buildInfoCommand({ files: ['rover.obs', 'base.nav'], countRecords: true }));
  assert.match(info.stdout, /epoch count: 201/);
  assert.match(info.stdout, /ephemeris count: \d+/);

  // Observation viewer input: the rover header has no position, so the tool seeds it from SPP.
  await run(buildVisibilityCommand({ obs: 'rover.obs', nav: 'base.nav' }));
  const vis = parseVisibilityCsv('rover_vis.csv', text('rover_vis.csv'));
  const visSummary = JSON.parse(text('rover_vis_summary.json'));
  log(`Visibility: ${vis.n} rows, ${vis.sats.length} satellites, position ${visSummary.receiver_position_source}`);
  assert.match(visSummary.receiver_position_source, /^spp-epoch-\d+$/);
  assert.equal(visSummary.epochs_processed, 201);
  assert.equal(vis.n, visSummary.rows_written);
  assert.ok(vis.sats.length >= 8);
  assert.ok(vis.lli.some((v) => v & 1), 'expected LLI slip flags in the rover data');

  const reference = parseSolution('reference.csv', text('reference.csv'));
  const origin = [reference.lat[0], reference.lon[0], reference.h[0]];

  await run(buildPostCommand({
    mode: 'kinematic', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', out: 'rover_rtk.pos', kml: true, verbose: true,
  }));
  const rtk = parseSolution('rover_rtk.pos', text('rover_rtk.pos'));
  const fixCount = rtk.q.filter((q) => q === Q.FIX).length;
  const fixErr = errorSummary(referenceErrors(rtk, reference, origin), (i) => isFixQuality(rtk.q[i]));
  log(`RTK: ${rtk.n} epochs, ${fixCount} FIX, FIX horizontal RMS ${fixErr.horizontalRms.toFixed(3)} m`);
  assert.equal(rtk.n, 201);
  assert.ok(fixCount >= 180, `expected >= 180 FIX epochs, got ${fixCount}`);
  assert.ok(fixErr.horizontalRms < 0.15, `FIX horizontal RMS ${fixErr.horizontalRms} m`);
  assert.match(text('rover_rtk.kml'), /<kml/);

  // "Save options" TOML through --config gives the same solution as the flags.
  const optionSet = {
    mode: 'static', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', preset: 'survey', ratio: '2.5',
    elevationMask: '12', kml: false, baseEcef: ['-3961905.0275', '3348993.7526', '3698211.7831'],
    extra: '--min-ar-sats 6',
  };
  await run(buildPostCommand({ ...optionSet, out: 'flags.pos' }));
  files.set('options.toml', new TextEncoder().encode(exportOptionsToml(optionSet)));
  await run(buildPostCommand({
    mode: 'static', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', kml: false, out: 'config.pos',
    extra: '--config options.toml', workspaceNames: [...files.keys()],
  }));
  assert.equal(text('config.pos'), text('flags.pos'), '--config TOML and flags differ');
  log('Options TOML: --config run identical to the flags run');

  // RTK + IMU (gnss_fuse, tight coupling, PPC Tokyo lever arm).
  await run(buildPostCommand({
    mode: 'rtk-imu', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', imu: 'imu.csv',
    leverArm: ['0.31', '0', '0.55'], tightCoupling: true, out: 'rover_fused.pos', kml: true,
  }));
  const fused = parseSolution('rover_fused.pos', text('rover_fused.pos'));
  const fusedRtk = parseSolution('rover_fused_rtk.pos', text('rover_fused_rtk.pos'));
  const fusedErr = errorSummary(referenceErrors(fused, reference, origin));
  const fusedRtkFix = fusedRtk.q.filter((q) => q === Q.FIX).length;
  log(`RTK + IMU: ${fused.n} fused epochs, horizontal RMS ${fusedErr.horizontalRms.toFixed(3)} m; RTK ${fusedRtk.n} epochs, ${fusedRtkFix} FIX`);
  assert.ok(fused.n >= 180, `fused epochs: ${fused.n}`);
  assert.ok(fusedErr.horizontalRms < 0.3, `fused horizontal RMS ${fusedErr.horizontalRms} m`);
  assert.equal(fusedRtk.n, 201);
  assert.ok(fusedRtkFix >= 180, `RTK FIX under fusion: ${fusedRtkFix}`);
  // Fused epochs carry no satellite count; the KML must still draw all of them.
  const fusedKml = text('rover_fused.kml').match(/<coordinates>([\s\S]*?)<\/coordinates>/g) || [];
  const fusedKmlPoints = fusedKml.join('\n').split('\n').filter((line) => /^-?\d/.test(line)).length;
  assert.equal(fusedKmlPoints, fused.n, `fused KML points: ${fusedKmlPoints}`);

  // Batch FGO (gnss_fgo, Eigen backend, real-data-float preset).
  await run(buildPostCommand({
    mode: 'fgo', rover: 'rover.obs', base: 'base.obs', nav: 'base.nav', fgoPreset: 'real-data-float', out: 'rover_fgo.pos',
  }));
  const fgo = parseSolution('rover_fgo.pos', text('rover_fgo.pos'));
  const fgoErr = errorSummary(referenceErrors(fgo, reference, origin));
  const fgoSummary = JSON.parse(text('rover_fgo_summary.json'));
  log(`FGO: ${fgo.n} epochs, horizontal RMS ${fgoErr.horizontalRms.toFixed(3)} m`);
  assert.equal(fgo.n, 201);
  assert.ok(fgoErr.horizontalRms < 0.3, `FGO horizontal RMS ${fgoErr.horizontalRms} m`);
  assert.ok(fgoSummary && typeof fgoSummary === 'object', 'FGO summary JSON');

  await run(buildPostCommand({ mode: 'single', rover: 'rover.obs', nav: 'base.nav', out: 'rover_spp.pos' }));
  const spp = parseSolution('rover_spp.pos', text('rover_spp.pos'));
  const sppErr = errorSummary(referenceErrors(spp, reference, origin));
  log(`SPP: ${spp.n} epochs, horizontal RMS ${sppErr.horizontalRms.toFixed(3)} m`);
  assert.equal(spp.n, 201);
  assert.ok(sppErr.horizontalRms < 5, `SPP horizontal RMS ${sppErr.horizontalRms} m`);
  assert.ok(JSON.parse(text('rover_spp_summary.json')));

  await run(buildPostCommand({
    mode: 'ppp-static', rover: 'synthetic_ppp.obs', sp3: 'synthetic_ppp.sp3', clk: 'synthetic_ppp.clk', out: 'ppp.pos',
  }));
  const ppp = parseSolution('ppp.pos', text('ppp.pos'));
  log(`PPP: ${ppp.n} epochs, first ${ppp.lat[0].toFixed(6)}, ${ppp.lon[0].toFixed(6)}`);
  assert.ok(ppp.n >= 1);
  // The synthetic receiver sits at 35N 139E.
  assert.ok(Math.abs(ppp.lat[ppp.n - 1] - 35) < 1e-4 && Math.abs(ppp.lon[ppp.n - 1] - 139) < 1e-4);

  if (options.samples) {
    for (const [tree, paths] of Object.entries(PPP_SAMPLES)) {
      for (const path of paths) files.set(basename(path), readFileSync(join(options.samples, tree, path)));
    }
    const ecefDistance = (s, xyz) => Math.hypot(s.x[s.n - 1] - xyz[0], s.y[s.n - 1] - xyz[1], s.z[s.n - 1] - xyz[2]);
    const horizontalError = (s, xyz) => {
      const [e, n] = enuFrame(...ecefToLlh(...xyz))(s.x[s.n - 1], s.y[s.n - 1], s.z[s.n - 1]);
      return Math.hypot(e, n);
    };

    // Galileo HAS, 30 min static each. Native gnss ppp: final positions below
    // (IDD: H 0.16 m from the OBE4 coordinate; E6-B: H 0.07 m from Kamakura's).
    await run(buildPostCommand({
      mode: 'ppp-static', rover: 'OBE42023229c.obs', nav: 'OBE42023229c.nav', corrections: 'has-idd',
      hasIdd: 'idd2023229c.rtc', maxEpochs: '1800', out: 'has_idd.pos',
    }));
    const hasIdd = parseSolution('has_idd.pos', text('has_idd.pos'));
    const hasIddDelta = ecefDistance(hasIdd, [4186704.083854, 834903.638673, 4723664.930961]);
    log(`HAS IDD: ${hasIdd.n} epochs, H ${horizontalError(hasIdd, [4186704.2262, 834903.7677, 4723664.9337]).toFixed(3)} m, `
      + `final ${(hasIddDelta * 1000).toFixed(2)} mm from native`);
    assert.equal(hasIdd.n, 1800);
    assert.ok(hasIddDelta < 0.05, `HAS IDD final position ${hasIddDelta} m from native`);
    await run(buildPostCommand({
      mode: 'ppp-static', rover: '046r_rnx.obs', nav: '046r_rnx.nav', corrections: 'has-sis',
      hasPages: '046r_gale6.txt', hasPagesFormat: 'cssrlib', maxEpochs: '1800', out: 'has_sis.pos',
    }));
    const hasSis = parseSolution('has_sis.pos', text('has_sis.pos'));
    const hasSisDelta = ecefDistance(hasSis, [-3962108.654427, 3381309.622378, 3668678.712291]);
    log(`HAS E6-B: ${hasSis.n} epochs, H ${horizontalError(hasSis, [-3962108.6836, 3381309.5672, 3668678.6720]).toFixed(3)} m, `
      + `final ${(hasSisDelta * 1000).toFixed(2)} mm from native`);
    assert.equal(hasSis.n, 1800);
    assert.ok(hasSisDelta < 0.05, `HAS E6-B final position ${hasSisDelta} m from native`);

    // BeiDou PPP-B2b (C59 stream; BDS on the B-CNAV1 records of the RINEX 4
    // NAV), 30 min static with the igs20 antenna model. Native gnss ppp: final
    // position below (H 0.11 m after 30 min, 0.01 m after the hour).
    await run(buildPostCommand({
      mode: 'ppp-static', rover: '046r_rnx.obs', nav: '046r_rnx.nav', corrections: 'b2b',
      b2bLog: '046r_bdsb2b.txt', antex: 'igs20.atx', elevationMask: '10', maxEpochs: '1800', out: 'b2b.pos',
    }));
    const b2b = parseSolution('b2b.pos', text('b2b.pos'));
    const b2bDelta = ecefDistance(b2b, [-3962108.350471, 3381309.406660, 3668678.442047]);
    log(`PPP-B2b: ${b2b.n} epochs, H ${horizontalError(b2b, [-3962108.6836, 3381309.5672, 3668678.6720]).toFixed(3)} m, `
      + `final ${(b2bDelta * 1000).toFixed(2)} mm from native`);
    assert.equal(b2b.n, 1800);
    assert.ok(b2bDelta < 0.05, `PPP-B2b final position ${b2bDelta} m from native`);

    // MADOCA PPP-AR with L6D ionosphere, 1 h kinematic (the matrix's pppar-ion
    // case). Native gnss ppp: 91 PPP FIX / 27 float, final position below.
    const madocaOpts = {
      mode: 'ppp-kinematic', rover: 'MIZU00JPN_R_20250910000_01D_30S_MO.rnx', nav: 'BRDM00DLR_S_20250910000_01D_MN.rnx',
      corrections: 'madoca', l6e: ['2025091A.204.l6', '2025091A.206.l6'], l6d: ['2025091A.200.l6', '2025091A.201.l6'],
      antex: 'igs20.atx', enableAr: true, maxEpochs: '120', out: 'mizu_madoca.pos',
    };
    await run(buildPostCommand(madocaOpts));
    const madoca = parseSolution('mizu_madoca.pos', text('mizu_madoca.pos'));
    const madocaFix = madoca.q.filter((q) => q === Q.PPP_FIX).length;
    const madocaDelta = ecefDistance(madoca, [-3857171.260557, 3108692.773214, 4004040.105784]);
    log(`MADOCA-PPP: ${madoca.n} epochs, ${madocaFix} PPP FIX (native 91), final ${(madocaDelta * 1000).toFixed(2)} mm from native`);
    assert.equal(madoca.n, 118);
    assert.ok(madocaFix >= 85, `MADOCA PPP FIX epochs: ${madocaFix}`);
    assert.ok(madocaDelta < 0.05, `MADOCA final position ${madocaDelta} m from native`);
    files.set('madoca.toml', new TextEncoder().encode(exportOptionsToml(madocaOpts)));
    // Options from the TOML (AR, ratio, convergence), inputs on the command line.
    await run(buildPostCommand({
      ...madocaOpts, enableAr: false, out: 'mizu_madoca_config.pos',
      extra: '--config madoca.toml', workspaceNames: [...files.keys()],
    }));
    assert.equal(text('mizu_madoca_config.pos'), text('mizu_madoca.pos'), 'MADOCA --config TOML and flags differ');

    // CLAS from the raw L6 log (native Compact SSR decoder), 300 epochs static.
    await run(buildPostCommand({
      mode: 'ppp-static', rover: '0627239Q.obs', nav: 'sept_2019239.nav', corrections: 'clas', clasL6: '2019239Q.l6',
      maxEpochs: '300', out: 'clas.pos',
    }));
    const clas = parseSolution('clas.pos', text('clas.pos'));
    const clasDelta = ecefDistance(clas, [-3957234.628684, 3310366.314382, 3737530.126659]);
    log(`CLAS: ${clas.n} epochs, final ${(clasDelta * 1000).toFixed(2)} mm from native`);
    assert.equal(clas.n, 300);
    assert.ok(clasDelta < 0.05, `CLAS final position ${clasDelta} m from native`);
  }

  // Canyon demo: I/Q in a 135 deg street -> software receiver -> SPP vs
  // map-aided ranging (2D RMS: native SPP 38.8 m, map-aided 1.8 m; wasm
  // floating point gives slightly different tracking, 42.2 m and 2.5 m).
  const canyon = buildCanyonCommands({ nav: 'signal_sim.nav', azimuth: 135, halfWidth: 10, height: 25, duration: 3 });
  for (const cmd of [canyon.sim, canyon.rx, canyon.spp, canyon.map]) await run(cmd);
  const canyonSats = JSON.parse(text('canyon_sim.json')).satellites;
  const canyonSpp = rms2d(canyonErrors(parseSolution('canyon_spp.pos', text('canyon_spp.pos')), CANYON_SCENE));
  const canyonMap = rms2d(canyonErrors(parseSolution('canyon_map.pos', text('canyon_map.pos')), CANYON_SCENE));
  log(`Canyon: ${canyonSats.filter((s) => s.propagation === 'NLOS').length} NLOS of ${canyonSats.length}, `
    + `SPP ${canyonSpp.toFixed(2)} m, map-aided ${canyonMap.toFixed(2)} m 2D RMS`);
  assert.ok(canyonSats.some((s) => s.propagation === 'NLOS'));
  assert.ok(canyonMap < 4, `map-aided 2D RMS ${canyonMap} m`);
  assert.ok(canyonSpp > 10, `SPP 2D RMS ${canyonSpp} m (expected the NLOS bias)`);

  // Visibility map over Tokyo Station: the 24 h grid and one street point.
  await run(buildCityVisibilityCommand({ spot: 'marunouchi' }));
  const sky = parseCityGrid(text('marunouchi_sky.json'));
  const meanLos = sky.mean_los_fraction.reduce((a, b) => a + b, 0) / sky.mean_los_fraction.length;
  log(`Visibility map: ${sky.times.length} hours, ${sky.open_cells} street cells, `
    + `${sky.times[0].satellites} satellites, mean LOS fraction ${meanLos.toFixed(2)}`);
  assert.equal(sky.times.length, 24);
  assert.ok(sky.open_cells > 1000 && sky.buildings.length > 50);
  assert.ok(sky.times.every((tm) => tm.satellites > 30));
  assert.ok(meanLos > 0.2 && meanLos < 0.9, `mean LOS fraction ${meanLos}`);
  await run(buildCityVisibilityCommand({ spot: 'marunouchi', point: [35.6812, 139.7650] }));
  const point = parseCityPoint(text('marunouchi_point.json'));
  assert.equal(point.skyline_deg.length, 360);
  assert.equal(point.sky.length, 24);

  // Radio propagation at the Marunouchi demo point: the page's NLOS error
  // (propview.js) matches the tool's, and at 13:00 JST the signal-level fix
  // is pulled off by the reflections while the 3D-map-aided one is not
  // (native: SPP 6-16 m, map-aided 0.7-2.7 m).
  const demo = SKY_SPOTS.marunouchi.demo;
  await run(buildCityVisibilityCommand({ spot: 'marunouchi', point: demo, paths: true }));
  const rays = parseCityPoint(text('marunouchi_point.json'));
  let compared = 0;
  rays.sky.forEach((step, k) => {
    const js = nlosError(satellitesFor(rays, k));
    if (!step.error_enu) { assert.equal(js, null); return; }
    const d = Math.hypot(js.east - step.error_enu[0], js.north - step.error_enu[1], js.up - step.error_enu[2]);
    assert.ok(d < Math.max(0.5, 0.03 * Math.hypot(...step.error_enu)), `hour ${k}: JS ${JSON.stringify(js)} vs ${step.error_enu}`);
    compared += 1;
  });
  assert.ok(compared > 20);
  const k13 = sky.times.findIndex((tm) => tm.utc.startsWith('2024-07-23T04:00'));
  const at13 = rays.sky[k13];

  // Walking the demo route (--track-csv / --track-json): every point ray-traced
  // at 13:00 JST, the C++ fix error equal to the page's, and the same as a
  // --point run at a route point.
  const walk = buildCityTrackCommand({ spot: 'marunouchi', route: SKY_SPOTS.marunouchi.route, start: '2024-07-23T04:00' });
  files.set(walk.csvName, new TextEncoder().encode(walk.csv));
  await run(walk.command);
  const trackJson = JSON.parse(text('marunouchi_track.json'));
  assert.equal(trackJson.times.length, 1);
  assert.equal(trackJson.points.length, walk.csv.trim().split('\n').length);
  let walked = 0;
  for (const p of trackJson.points) {
    const step = p.sky[0];
    if (p.indoor || !step.error_enu) continue;
    const js = nlosError(satellitesFor(p, 0));
    assert.ok(Math.hypot(js.east - step.error_enu[0], js.north - step.error_enu[1]) < Math.max(0.5, 0.03 * step.error_2d_m));
    walked += 1;
  }
  const mid = trackJson.points[Math.floor(trackJson.points.length / 2)];
  await run(buildCityVisibilityCommand({ spot: 'marunouchi', point: [mid.lat, mid.lon], paths: true }));
  const midPoint = parseCityPoint(text('marunouchi_point.json'));
  assert.deepEqual(midPoint.sky[k13].error_enu, mid.sky[0].error_enu);
  const errs = trackJson.points.filter((p) => !p.indoor && p.sky[0].error_2d_m !== null).map((p) => p.sky[0].error_2d_m);
  log(`Route: ${trackJson.points.length} points, ${walked} with a fix, NLOS error mean ${(errs.reduce((a, b) => a + b, 0) / errs.length).toFixed(1)} m, max ${Math.max(...errs)} m`);
  assert.ok(walked > trackJson.points.length * 0.8 && Math.max(...errs) > 20);
  log(`Propagation: ${at13.los} LOS, ${at13.nlos} NLOS, ${at13.blocked} blocked at 13:00 JST, NLOS error ${at13.error_2d_m} m`);
  assert.ok(at13.nlos > 3 && at13.error_2d_m > 5);
  const prop = buildPropagationCommands({
    spot: 'marunouchi', lat: rays.lat, lon: rays.lon, height: rays.antenna_up_m, week: sky.times[k13].week, tow: sky.times[k13].tow - 0.5,
  });
  for (const cmd of [prop.sim, prop.rx, prop.spp, prop.map]) await run(cmd);
  const toPoint = enuFrame(rays.lat, rays.lon, rays.antenna_up_m);
  const offsets = (name) => {
    const sol = parseSolution(name, text(name));
    return Array.from({ length: sol.n }, (_, i) => { const [e, n] = toPoint(sol.x[i], sol.y[i], sol.z[i]); return Math.hypot(e, n); });
  };
  const sppOff = offsets('prop_spp.pos');
  const mapOff = offsets('prop_map.pos');
  const mean = (v) => v.reduce((a, b) => a + b, 0) / v.length;
  log(`Propagation signal check: SPP ${mean(sppOff).toFixed(1)} m, 3D-map-aided ${mean(mapOff).toFixed(1)} m (mean 2D)`);
  assert.ok(mean(mapOff) < 5, `map-aided ${mapOff}`);
  assert.ok(mean(sppOff) > 2 * mean(mapOff), `SPP ${sppOff} vs map-aided ${mapOff}`);

  // Signal simulator page: 8 s of the demo route by car.
  const driveOpts = {
    spot: 'marunouchi', points: trackJson.points.map((p) => [p.lat, p.lon, p.antenna_up_m]), week: sky.times[k13].week,
    tow: sky.times[k13].tow - 0.5, speed: 10, seconds: 8,
    prns: trackJson.points[0].sky[0].satellites.map((s) => s.id).filter((id) => 'GJEC'.includes(id[0])),
  };
  const drive = buildSimulatorCommands({ ...driveOpts, iq: true });
  files.set(drive.csvName, Buffer.from(drive.csv));
  for (const cmd of [drive.sim, drive.rx, drive.spp, drive.map]) await run(cmd);
  const driven = compareTracks(parseTruthCsv(text('sim_truth.csv'), sky), parseSolution('sim.pos', text('sim.pos')),
    { week: sky.times[k13].week, tow: sky.times[k13].tow - 0.5 }, sky);
  log(`Simulated drive: ${driven.stats.n} fixes, off by ${driven.stats.mean.toFixed(1)} m on average, ${driven.stats.max.toFixed(1)} m at worst`);
  assert.ok(driven.stats.n >= 12 && driven.stats.mean < 10, JSON.stringify(driven.stats));
  const aided = compareTracks(parseTruthCsv(text('sim_truth.csv'), sky), parseSolution('sim_map.pos', text('sim_map.pos')),
    { week: sky.times[k13].week, tow: sky.times[k13].tow - 0.5 }, sky);
  log(`The same with the city model: off by ${aided.stats.mean.toFixed(1)} m on average, ${aided.stats.max.toFixed(1)} m at worst`);
  assert.ok(aided.stats.n >= 12 && aided.stats.mean < driven.stats.mean, JSON.stringify(aided.stats));
  assert.doesNotMatch(text('sim.obs'), /^[JEC]\d\d/m);
  // With QZSS, Galileo and BeiDou, all in one RINEX file.
  const withQzss = buildSimulatorCommands({ ...driveOpts, seconds: 5, qzss: true, galileo: true, beidou: true, iq: true });
  for (const cmd of [withQzss.sim, withQzss.rx, withQzss.spp, withQzss.map]) await run(cmd);
  const seen = [...new Set(text('sim.obs').match(/^[GJEC]\d\d(?= )/gm))].sort();
  log(`The same with QZSS, Galileo and BeiDou: ${seen.join(' ')}`);
  assert.ok(seen.includes('J07') && seen.includes('G11') && ['E', 'C'].every((system) => seen.filter((id) => id[0] === system).length >= 3), seen.join(' '));

  // The observations computed at once, and RTK on two and three frequencies.
  const quick = buildSimulatorCommands({ ...driveOpts, qzss: true, galileo: true, beidou: true, openSky: true, rtk: true });
  for (const cmd of [quick.sim, quick.spp, quick.rtk.base]) await run(cmd);
  const computed = compareTracks(parseTruthCsv(text('sim_truth.csv'), sky), parseSolution('sim.pos', text('sim.pos')),
    { week: sky.times[k13].week, tow: sky.times[k13].tow - 0.5 }, sky);
  log(`Computed observations: off by ${computed.stats.mean.toFixed(1)} m on average`);
  assert.ok(computed.stats.n >= 14 && computed.stats.mean < 3, JSON.stringify(computed.stats));
  for (const level of quick.rtk.levels.slice(1)) {
    await run(level.rover);
    await run(level.solves[0]);
    const [name] = level.solves[0].outputs;
    const { fixes } = compareTracks(parseTruthCsv(text('sim_truth.csv'), sky), parseSolution(name, text(name)),
      { week: sky.times[k13].week, tow: sky.times[k13].tow - 0.5 }, sky);
    const fixed = fixes.filter((f) => f.q === Q.FIX);
    log(`RTK on ${level.bands}: ${fixed.length} of ${fixes.length} epochs fixed, at worst ${(100 * Math.max(...fixed.map((f) => f.error))).toFixed(1)} cm off`);
    assert.ok(fixed.length >= 10 && fixed.every((f) => f.error < 0.05), JSON.stringify(fixed));
  }

  // The same at the New York demo point (OpenStreetMap buildings, 13:00 EDT
  // = 17:00 UTC; native: SPP 34-45 m, map-aided 0.8-2.1 m).
  const ny = SKY_SPOTS.midtown;
  await run(buildCityVisibilityCommand({ spot: 'midtown', point: ny.demo, paths: true }));
  const nyRays = parseCityPoint(text('midtown_point.json'));
  const nyK = nyRays.times.findIndex((tm) => tm.utc.startsWith('2024-07-23T17:00'));
  log(`New York: ${nyRays.sky[nyK].los} LOS, ${nyRays.sky[nyK].nlos} NLOS, ${nyRays.sky[nyK].blocked} blocked at 13:00 EDT`);
  assert.ok(!nyRays.indoor && nyRays.sky[nyK].nlos > 3);
  const nyProp = buildPropagationCommands({
    spot: 'midtown', lat: nyRays.lat, lon: nyRays.lon, height: nyRays.antenna_up_m,
    week: nyRays.times[nyK].week, tow: nyRays.times[nyK].tow - 0.5,
  });
  for (const cmd of [nyProp.sim, nyProp.rx, nyProp.spp, nyProp.map]) await run(cmd);
  const nyPoint = enuFrame(nyRays.lat, nyRays.lon, nyRays.antenna_up_m);
  const nyOffsets = (name) => {
    const sol = parseSolution(name, text(name));
    return Array.from({ length: sol.n }, (_, i) => { const [e, n] = nyPoint(sol.x[i], sol.y[i], sol.z[i]); return Math.hypot(e, n); });
  };
  const nySpp = nyOffsets('prop_spp.pos');
  const nyMap = nyOffsets('prop_map.pos');
  log(`New York signal check: SPP ${mean(nySpp).toFixed(1)} m, 3D-map-aided ${mean(nyMap).toFixed(1)} m (mean 2D)`);
  assert.ok(mean(nyMap) < 5, `New York map-aided ${nyMap}`);
  assert.ok(mean(nySpp) > 2 * mean(nyMap), `New York SPP ${nySpp} vs map-aided ${nyMap}`);

  // Spoofing demo: clean sky first (no alarm, fix at the receiver), then a
  // spoofer pulling the fix to Tokyo Tower (alarm, fix at the tower).
  const fixOf = (name) => {
    const sol = parseSolution(name, text(name));
    return [sol.lat[sol.n - 1], sol.lon[sol.n - 1]];
  };
  const horizontal = ([lat1, lon1], [lat2, lon2]) => {
    const dn = (lat2 - lat1) * Math.PI / 180 * 6378137;
    const de = (lon2 - lon1) * Math.PI / 180 * 6378137 * Math.cos(lat1 * Math.PI / 180);
    return Math.hypot(dn, de);
  };
  for (const attack of [false, true]) {
    const spoof = buildSpoofCommands({ nav: 'signal_sim.nav', attack, target: 'tower' });
    for (const cmd of [spoof.sim, spoof.rx, spoof.spp]) await run(cmd);
    const checks = JSON.parse(text('spoof_rx.json')).spoofing;
    const fix = fixOf('spoof_spp.pos');
    const target = attack ? SPOOF_TARGETS.tower : CANYON_SCENE;
    const miss = horizontal(fix, [target.lat, target.lon]);
    log(`Spoofing ${attack ? 'attack' : 'clean'}: alarm ${checks.alarm} (duplicate PRNs ${checks.duplicate_prns}, `
      + `C/N0 std ${checks.cn0_std_db.toFixed(2)} dB), fix ${miss.toFixed(1)} m from ${attack ? 'the tower' : 'the receiver'}`);
    assert.equal(checks.alarm, attack);
    assert.ok(miss < 30, `spoofing ${attack ? 'attack' : 'clean'} fix ${miss} m off`);
  }
  // Jamming: a tone 40 dB above the satellites leaves no position (signal-rx
  // exits with 2), the notch brings it back.
  for (const notch of [false, true]) {
    const jam = buildSpoofCommands({ nav: 'signal_sim.nav', attack: false, jam: 'cw', jamJs: 40, notch });
    await run(jam.sim);
    await run(jam.rx, { okCodes: notch ? [0] : [2] });
    const rx = JSON.parse(text('spoof_rx.json'));
    const synced = rx.channels.filter((c) => c.frame_synced).length;
    assert.equal(rx.interference.detected, true);
    assert.equal(JSON.parse(text('spoof_spectrum.json')).input_db.length, 256);
    log(`Jamming ${notch ? 'with' : 'without'} the notch: ${synced} satellites synced`);
    if (!notch) {
      assert.ok(synced < 4, `jammed: ${synced} satellites`);
      continue;
    }
    await run(jam.spp);
    const miss = horizontal(fixOf('spoof_spp.pos'), [CANYON_SCENE.lat, CANYON_SCENE.lon]);
    log(`Position after the notch: ${miss.toFixed(1)} m off`);
    assert.ok(miss < 30, `notched fix ${miss} m off`);
  }
  // ... and at the visitor's own position (here London, 15:00 UTC), the
  // spoofer pushing the fix 3 km east.
  const london = spoofSceneAt(51.5007, -0.1246, 20, new Date(Date.UTC(2026, 0, 1, 15)));
  const away = buildSpoofCommands({ nav: london.nav, attack: true, target: 'e3k' }, london);
  for (const cmd of [away.sim, away.rx, away.spp]) await run(cmd);
  const awayChecks = JSON.parse(text('spoof_rx.json')).spoofing;
  const awayFix = fixOf('spoof_spp.pos');
  const east = horizontal([london.lat, london.lon], [london.lat, awayFix[1]]) * Math.sign(awayFix[1] - london.lon);
  const awayMiss = Math.hypot(east - 3000, horizontal([london.lat, london.lon], [awayFix[0], london.lon]));
  log(`Spoofing at your position (London): alarm ${awayChecks.alarm}, fix ${awayMiss.toFixed(1)} m from 3 km east`);
  assert.equal(awayChecks.alarm, true);
  assert.ok(awayMiss < 30, `spoofing at your position: fix ${awayMiss} m off`);

  // ... and in a New York street at 13:00 EDT (OpenStreetMap buildings): the
  // real signals are mostly blocked, the spoofer leads the fix 300 m north
  // and only the few real signals left show the second peak (native: 8
  // channels, 3 with two peaks, fix 298 m north).
  const nyc = buildSpoofCityCommands('midtown');
  await run(nyc.grid);
  await run(nyc.point);
  const nycPoint = parseCityPoint(text('spoof_point.json'));
  const nycScene = spoofSceneInCity('midtown', nycPoint, nycPoint.times.findIndex((tm) => tm.utc.startsWith('2024-07-23T17:00')));
  const street = buildSpoofCommands({ nav: nycScene.nav, attack: true, target: 'n300' }, nycScene);
  for (const cmd of [street.sim, street.rx, street.spp]) await run(cmd);
  const streetChecks = JSON.parse(text('spoof_rx.json')).spoofing;
  const streetFix = fixOf('spoof_spp.pos');
  const north = (streetFix[0] - nycScene.lat) * Math.PI / 180 * 6378137;
  const streetMiss = Math.hypot(north - 300, horizontal([nycScene.lat, nycScene.lon], [nycScene.lat, streetFix[1]]));
  log(`Spoofing in a New York street: alarm ${streetChecks.alarm} (duplicate PRNs ${streetChecks.duplicate_prns}), `
    + `fix ${streetMiss.toFixed(1)} m from 300 m north`);
  assert.equal(streetChecks.alarm, true);
  assert.ok(streetMiss < 30, `spoofing in a street: fix ${streetMiss} m off`);

  // Attitude from four antennas on a drone (drone.html), without and with IMU. Native gnss multi-antenna on the same files:
  // 396 epochs, 95 % within 2.18 degrees; 379 epochs, 95 % within 1.11 degrees.
  const truth = parseFlight('drone_truth.csv', text('drone_truth.csv'));
  for (const [imu, epochs, p95] of [[null, 396, 2.18], ['drone_imu.csv', 379, 1.11]]) {
    await run(buildMultiAntennaCommand({ ...DRONE_SAMPLE, imu, out: 'drone_attitude.csv' }));
    const flight = parseFlight('drone_attitude.csv', text('drone_attitude.csv'));
    const errors = attitudeErrors(flight, truth);
    log(`Drone attitude${imu ? ' with IMU' : ''}: ${flight.n} epochs, 95 % within ${errors.p95.toFixed(2)} degrees`);
    assert.equal(flight.n, epochs);
    assert.ok(Math.abs(errors.p95 - p95) < 0.02, `drone attitude: p95 ${errors.p95}, native ${p95}`);
  }
  // Five real antennas on a platform turned by about 90 degrees (native: 80 epochs, 89.72 degrees).
  await run(buildMultiAntennaCommand({ ...TURN_SAMPLE, out: 'turntable_attitude.csv' }));
  const platform = parseFlight('turntable_attitude.csv', text('turntable_attitude.csv'));
  log(`Real platform: ${platform.n} epochs, turned by ${headingChange(platform).toFixed(1)} degrees`);
  assert.equal(platform.n, 80);
  assert.ok(Math.abs(headingChange(platform) - 89.72) < 0.05, `platform turned by ${headingChange(platform)}`);

  // Argument errors come back as a non-zero exit code, not a crash.
  const bad = await runTool(await factoryFor('gnss_solve'), { args: ['--no-such-option'] });
  process.exitCode = 0;
  assert.notEqual(bad.exitCode, 0);
  log('wasm smoke test passed');
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const args = process.argv.slice(2);
  const samplesAt = args.indexOf('--samples');
  const samples = samplesAt >= 0 ? resolve(args.splice(samplesAt, 2)[1]) : null;
  const dist = resolve(args[0] || 'build-wasm/wasm/dist');
  await runSmoke(async (tool) => (await import(pathToFileURL(join(dist, `${tool}.js`)).href)).default, console.log, { samples });
}
