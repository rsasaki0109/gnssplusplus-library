#!/usr/bin/env node
// Data of the film about the warning of the IMU: node make_data.mjs OUT_DIR [path of gnss_multi_antenna]
//
// The simulated flight of web/drone.html with rotors that shake the IMU by 30 m/s^2, as the page makes them, computed by the native
// gnss_multi_antenna with the same options. Writes warning.json: attitudes, errors and the warning as the program printed it. Seconds.
import { spawnSync } from 'node:child_process';
import { copyFileSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { buildMultiAntennaCommand } from '../../../web/js/commands.js';
import { attitudeAt, DRONE_SAMPLE, errorSummary, imuWarning, parseFlight } from '../../../web/js/flight_data.js';
import { rotorShake } from '../../../web/js/rotor_shake.js';

const ROOT = fileURLToPath(new URL('../../..', import.meta.url)), from = (name) => path.join(ROOT, 'tests/fixtures', name === DRONE_SAMPLE.nav ? 'signal_sim/base.nav' : name.replace('drone_', 'multi_antenna_flight/')); // as wasm/assemble_site.py
const [out, program = path.join(ROOT, 'build/apps/gnss_multi_antenna')] = process.argv.slice(2), LEVEL = 30;
const folder = mkdtempSync(path.join(tmpdir(), 'warning-'));
for (const name of [...DRONE_SAMPLE.antennas.map((a) => a.obs), DRONE_SAMPLE.nav]) copyFileSync(from(name), path.join(folder, name));
const truth = parseFlight('truth.csv', readFileSync(from('drone_truth.csv'), 'utf8'));
writeFileSync(path.join(folder, 'imu.csv'), rotorShake(readFileSync(from('drone_imu.csv'), 'utf8')).shaken(LEVEL, false));
const start = truth.t[0], rows = (f) => ({ t: [...f.t].map((t) => +(t - start).toFixed(3)), R: [...f.t].map((t) => [...attitudeAt(f, t).R].map((v) => +v.toFixed(5))) });
const data = { level: LEVEL, places: DRONE_SAMPLE.antennas.map((a) => a.place), truth: rows(truth), runs: {} };
for (const [name, imu, imuCheck] of [['antennas', null, false], ['believed', 'imu.csv', false], ['doubted', 'imu.csv', true]]) {
  const { args } = buildMultiAntennaCommand({ nav: DRONE_SAMPLE.nav, antennas: DRONE_SAMPLE.antennas, imu, rest: null, imuCheck, out: 'attitude.csv' });
  const ran = spawnSync(program, args.map((a) => a.replace(/^\/(in|out)\//, '')), { cwd: folder, encoding: 'utf8' }); if (ran.status) throw new Error(ran.stderr);
  const flight = parseFlight('attitude.csv', readFileSync(path.join(folder, 'attitude.csv'), 'utf8')), errors = errorSummary(flight, truth);
  data.runs[name] = { ...rows(flight), off: { t: [...errors.t].map((t) => +(t - start).toFixed(3)), value: [...errors.value].map((v) => +v.toFixed(3)) }, p95: errors.p95 };
  if (name === 'believed') { data.warned = imuWarning(ran.stderr) - start; data.warning = /^Warning.*$/m.exec(ran.stderr)[0]; }
  console.log(name, errors.p95.toFixed(2), ran.stderr.trim());
}
writeFileSync(path.join(out, 'warning.json'), JSON.stringify(data)); rmSync(folder, { recursive: true });
