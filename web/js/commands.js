// Maps GUI settings to the argv of the native CLI tools. Pure functions,
// shared by the browser app and the Node tests, so a browser run can always
// be repeated with the printed `gnss ...` command.

import { ecefToLlh, llhToEcef } from './geo.js';

export const IN_DIR = '/in';
export const OUT_DIR = '/out';

// Native executable -> `gnss` dispatcher sub-command (apps/gnss.py).
export const DISPATCH_NAMES = {
  gnss_spp: 'spp',
  gnss_solve: 'solve',
  gnss_ppp: 'ppp',
  gnss_convert: 'convert',
  gnss_rinex_info: 'rinex-info',
  gnss_visibility: 'visibility',
  gnss_fuse: 'fuse',
  gnss_fgo: 'fgo',
  gnss_signal_sim: 'signal-sim',
  gnss_signal_rx: 'signal-rx',
  gnss_city_visibility: 'city-visibility',
  gnss_multi_antenna: 'multi-antenna',
};

export const POST_MODES = {
  single: { tool: 'gnss_spp', label: 'Single (SPP)', needs: ['rover', 'nav'] },
  kinematic: { tool: 'gnss_solve', label: 'Kinematic RTK', rtkMode: 'kinematic', needs: ['rover', 'base', 'nav'] },
  static: { tool: 'gnss_solve', label: 'Static RTK', rtkMode: 'static', needs: ['rover', 'base', 'nav'] },
  'moving-base': { tool: 'gnss_solve', label: 'Moving-base RTK', rtkMode: 'moving-base', needs: ['rover', 'base', 'nav'] },
  'rtk-imu': { tool: 'gnss_fuse', label: 'Kinematic RTK + IMU', needs: ['rover', 'base', 'nav', 'imu'] },
  fgo: { tool: 'gnss_fgo', label: 'Kinematic FGO (batch, experimental)', needs: ['rover', 'base', 'nav'] },
  'ppp-kinematic': { tool: 'gnss_ppp', label: 'PPP Kinematic', pppMotion: '--kinematic', needs: ['rover'] },
  'ppp-static': { tool: 'gnss_ppp', label: 'PPP Static', pppMotion: '--static', needs: ['rover'] },
};

export const RTK_PRESETS = ['survey', 'low-cost', 'moving-base', 'odaiba', 'urban', 'robot'];
// Presets of gnss fuse only; each stands for a whole set of options, tight coupling included.
export const VEHICLE_PRESETS = ['vehicle-attitude', 'vehicle-attitude-outage'];
export const OUTAGE_OUTPUT_S = '0.2';
// Roll, pitch and yaw floor (deg) for an IMU whose mounting angle was never measured: docs/tilt_sigma_check.md
export const MOUNTING_FLOOR_DEG = ['0.5', '0.5', '1'];
/** Fuse options behind `attitudeErrors`: [flag, value or true]. The vehicle presets scale the yaw sigma already. */
export const attitudeErrorFlags = (preset) => [
  ...(VEHICLE_PRESETS.includes(preset) ? [] : [['--attitude-yaw-sigma-scaling', true]]),
  ['--attitude-tilt-sigma-scaling', true], ['--attitude-sigma-floor-deg', MOUNTING_FLOOR_DEG],
];
export const RTK_IONO = ['auto', 'off', 'iflc', 'est'];
export const IMU_FORMATS = ['ppc', 'rtklibexplorer-sf'];
export const FGO_PRESETS = ['real-data-float', 'real-data-fixed', 'default'];

// PPP correction sources: broadcast / precise products (NAV, SP3, CLK),
// Galileo HAS from the internet distribution (IDD, RTCM 3 SSR) or from E6-B
// pages logged by a receiver (docs/galileo_has.md), BeiDou PPP-B2b from the
// B2b messages a receiver logged (docs/bds_ppp_b2b.md), QZSS MADOCA-PPP from
// raw L6E (+ L6D ionosphere) logs, or QZSS CLAS from a raw L6 log
// (experimental, docs/use_cases/clas_submeter.md).
export const PPP_CORRECTIONS = ['products', 'has-idd', 'has-sis', 'b2b', 'madoca', 'clas'];
const CORRECTION_NAMES = {
  'has-idd': 'Galileo HAS', 'has-sis': 'Galileo HAS', b2b: 'BeiDou PPP-B2b', madoca: 'MADOCA-PPP', clas: 'CLAS',
};
// gnss ppp --has-pages-format for each page log kind (formats.js sniffKind).
export const HAS_PAGE_FORMATS = { has: 'cssrlib', ubx: 'ubx', sbf: 'sbf' };
// MADOCA PPP-AR as MADOCALIB's pppar sample and the CI MADOCA release matrix
// (scripts/ci/run_madoca_release_matrix.py) run it.
export const MADOCA_AR = {
  ratio: 1.5,
  convergence: ['--convergence-policy', 'local-enu',
    '--convergence-threshold-horizontal', '0.75', '--convergence-threshold-vertical', '1.25'],
};

/** Shell-like split: whitespace separated, '...' and "..." group, \ escapes. */
export function splitArgs(text) {
  const out = [];
  let cur = '';
  let quote = null;
  let any = false;
  for (let i = 0; i < (text || '').length; i += 1) {
    const ch = text[i];
    if (quote) {
      if (ch === quote) quote = null;
      else if (ch === '\\' && quote === '"' && i + 1 < text.length) cur += text[++i];
      else cur += ch;
    } else if (ch === '"' || ch === "'") {
      quote = ch; any = true;
    } else if (ch === '\\' && i + 1 < text.length) {
      cur += text[++i]; any = true;
    } else if (/\s/.test(ch)) {
      if (any || cur) out.push(cur);
      cur = ''; any = false;
    } else {
      cur += ch; any = true;
    }
  }
  if (quote) throw new Error('unterminated quote in extra arguments');
  if (any || cur) out.push(cur);
  return out;
}

function quoteForShell(arg) {
  return /^[\w@%+=:,./-]+$/.test(arg) ? arg : `'${arg.replace(/'/g, "'\\''")}'`;
}

function finite(value) {
  if (value === undefined || value === null || String(value).trim() === '') return null;
  const n = Number(value);
  if (!Number.isFinite(n)) throw new Error(`not a number: ${value}`);
  return n;
}

// Epoch / record counts and GPS weeks: the tools refuse anything but a whole,
// non-negative number (apps/native/cli_numbers.hpp).
function count(value, label) {
  const n = finite(value);
  if (n !== null && (!Number.isInteger(n) || n < 0)) {
    throw new Error(`${label} must be a whole number >= 0: ${value}`);
  }
  return n;
}

/**
 * Small builder that keeps the wasm argv (absolute /in, /out paths) and the
 * display argv (bare file names) in step.
 */
class Command {
  constructor(tool) {
    this.tool = tool;
    this.args = [];
    this.display = [];
    this.inputs = [];   // workspace file names to mount under IN_DIR
    this.outputs = [];  // file names the run is expected to write under OUT_DIR
  }

  flag(...tokens) {
    this.args.push(...tokens.map(String));
    this.display.push(...tokens.map(String));
    return this;
  }

  input(option, name) {
    if (!this.inputs.includes(name)) this.inputs.push(name);
    if (option) this.flag(option);
    this.args.push(`${IN_DIR}/${name}`);
    this.display.push(name);
    return this;
  }

  /** written: the files the tool makes of `name`, when it is not that one. */
  output(option, name, written = [name]) {
    this.outputs.push(...written);
    if (option) this.flag(option);
    this.args.push(`${OUT_DIR}/${name}`);
    this.display.push(name);
    return this;
  }

  /** Free-form extra arguments; a token equal to a workspace file name becomes an input. */
  extra(text, workspaceNames = []) {
    for (const token of splitArgs(text)) {
      if (workspaceNames.includes(token)) this.input(null, token);
      else this.flag(token);
    }
    return this;
  }

  result() {
    const dispatch = DISPATCH_NAMES[this.tool] || this.tool;
    return {
      tool: this.tool,
      args: this.args,
      inputs: this.inputs,
      outputs: this.outputs,
      commandLine: ['gnss', dispatch, ...this.display].map(quoteForShell).join(' '),
    };
  }
}

function stem(name) {
  return name.replace(/\.[^./]*$/, '') || name;
}

/** Default solution file name for a rover observation file. */
export function defaultPosName(rover, mode, corrections) {
  let suffix = { single: 'spp', 'ppp-kinematic': 'ppp', 'ppp-static': 'ppp', 'rtk-imu': 'fused', fgo: 'fgo' }[mode] || 'rtk';
  if (suffix === 'ppp' && (corrections === 'madoca' || corrections === 'clas')) suffix = corrections;
  if (suffix === 'ppp' && (corrections === 'has-idd' || corrections === 'has-sis')) suffix = 'has';
  if (suffix === 'ppp' && corrections === 'b2b') suffix = 'b2b';
  return `${stem(rover || 'solution')}_${suffix}.pos`;
}

/**
 * Post-processing (RTKPOST equivalent).
 * opts: { mode, rover, base, nav, sp3, clk, out, elevationMask, maxEpochs,
 *         preset, iono, ratio, baseEcef: [x,y,z] | null, kml, verbose,
 *         ionoFree, enableAr, realtime, combined, imu, leverArm: [x,y,z] | null, tightCoupling,
 *         imuFormat, attitude, attitudeErrors, mountingPitch, outageOutput, fgoPreset, corrections, l6e: [names], l6d: [names],
 *         clasL6, hasIdd, hasPages, hasPagesFormat, b2bLog, antex, dcb, extra, workspaceNames }
 */
export function buildPostCommand(opts) {
  const mode = POST_MODES[opts.mode];
  if (!mode) throw new Error(`unknown positioning mode: ${opts.mode}`);
  for (const role of mode.needs) {
    const what = { nav: 'a navigation', imu: 'an IMU (CSV)' }[role] || `a ${role}`;
    if (!opts[role]) throw new Error(`${mode.label} needs ${what} file`);
  }
  if (mode.needs.includes('base') && opts.base === opts.rover) throw new Error('Rover and base are the same file: choose the base station file');
  const corrections = mode.tool === 'gnss_ppp' ? opts.corrections || 'products' : 'products';
  if (!PPP_CORRECTIONS.includes(corrections)) throw new Error(`unknown PPP corrections: ${corrections}`);
  const l6e = opts.l6e || [];
  const l6d = opts.l6d || [];
  if (mode.tool === 'gnss_ppp') {
    if (corrections === 'products' && !opts.nav && !(opts.sp3 && opts.clk)) {
      throw new Error('PPP needs a navigation file or both SP3 and CLK products');
    }
    if (corrections !== 'products' && !opts.nav) {
      throw new Error(`${CORRECTION_NAMES[corrections]} needs a navigation file (broadcast ephemeris)`);
    }
    if (corrections === 'madoca' && l6e.length === 0) throw new Error('MADOCA-PPP needs at least one L6E file');
    if (corrections === 'clas' && !opts.clasL6) throw new Error('CLAS needs an L6 file');
    if (corrections === 'has-idd' && !opts.hasIdd) throw new Error('Galileo HAS (IDD) needs an RTCM 3 SSR file');
    if (corrections === 'has-sis' && !opts.hasPages) throw new Error('Galileo HAS (E6-B) needs a page log');
    if (corrections === 'has-sis' && !Object.values(HAS_PAGE_FORMATS).includes(opts.hasPagesFormat || 'cssrlib')) {
      throw new Error(`unknown HAS page log format: ${opts.hasPagesFormat}`);
    }
    if (corrections === 'b2b' && !opts.b2bLog) throw new Error('BeiDou PPP-B2b needs a B2b message log');
  }
  // --realtime (gnss spp / solve / ppp): no data from after each epoch, so
  // no final (post-processed) orbit / clock products either.
  if (opts.realtime && !['gnss_spp', 'gnss_solve', 'gnss_ppp'].includes(mode.tool)) {
    throw new Error(`${mode.label} has no real-time equivalent mode`);
  }
  if (opts.realtime && mode.tool !== 'gnss_solve' && corrections === 'products' && (opts.sp3 || opts.clk)) {
    throw new Error('Real-time equivalent (--realtime) cannot use SP3 / CLK products (they are post-processed)');
  }
  // --combined (gnss solve / ppp): a backward pass over the same epochs, so
  // it uses every later epoch. Not CLAS, whose state only runs forward.
  if (opts.combined && !['gnss_solve', 'gnss_ppp'].includes(mode.tool)) {
    throw new Error(`${mode.label} has no forward + backward mode`);
  }
  if (opts.combined && mode.tool === 'gnss_ppp' && corrections === 'clas') {
    throw new Error('CLAS has no forward + backward mode');
  }
  if (opts.combined && opts.realtime) {
    throw new Error('Forward + backward (--combined) uses later epochs: it cannot be real-time equivalent');
  }
  const out = opts.out || defaultPosName(opts.rover, opts.mode, corrections);
  const elevation = finite(opts.elevationMask);
  const maxEpochs = count(opts.maxEpochs, 'Max epochs');
  const cmd = new Command(mode.tool);

  if (mode.tool === 'gnss_spp') {
    cmd.input('--obs', opts.rover).input('--nav', opts.nav);
    if (opts.sp3) cmd.input('--sp3', opts.sp3);
    if (opts.clk) cmd.input('--clk', opts.clk);
    cmd.output('--out', out);
    if (elevation !== null) cmd.flag('--elevation-mask-deg', elevation);
    if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
    if (opts.ionoFree) cmd.flag('--ionosphere-free');
    if (opts.realtime) cmd.flag('--realtime');
    cmd.output('--summary-json', `${stem(out)}_summary.json`);
  } else if (mode.tool === 'gnss_solve') {
    cmd.input('--rover', opts.rover).input('--base', opts.base).input('--nav', opts.nav);
    cmd.output('--out', out);
    cmd.flag('--mode', mode.rtkMode);
    if (opts.preset) cmd.flag('--preset', opts.preset);
    if (opts.iono && opts.iono !== 'auto') cmd.flag('--iono', opts.iono);
    const ratio = finite(opts.ratio);
    if (ratio !== null) cmd.flag('--ratio', ratio);
    if (elevation !== null) cmd.flag('--elevation-mask-deg', elevation);
    if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
    if (opts.baseEcef) {
      const xyz = opts.baseEcef.map(finite);
      if (xyz.length !== 3 || xyz.some((v) => v === null)) throw new Error('base ECEF needs X, Y and Z');
      cmd.flag('--base-ecef', ...xyz);
    }
    if (opts.kml) cmd.output('--kml', `${stem(out)}.kml`);
    else cmd.flag('--no-kml');
    if (opts.verbose) cmd.flag('--verbose');
    if (opts.realtime) cmd.flag('--realtime');
    if (opts.combined) cmd.flag('--combined');
  } else if (mode.tool === 'gnss_fuse') {
    // GNSS/IMU fusion: the fused trajectory (--out) plus the RTK solution the
    // fusion ran on (--rtk-pos-out), which --navi776-tc refines with the IMU.
    cmd.input('--rover', opts.rover).input('--base', opts.base).input('--nav', opts.nav).input('--imu', opts.imu);
    cmd.output('--out', out);
    cmd.output('--rtk-pos-out', `${stem(out)}_rtk.pos`);
    if (opts.imuFormat && opts.imuFormat !== 'ppc') cmd.flag('--imu-format', opts.imuFormat);
    if (opts.leverArm) {
      const arm = opts.leverArm.map((v) => finite(v) ?? 0);
      if (arm.some((v) => v !== 0)) cmd.flag('--lever-arm', arm.join(','));
    }
    // Given again, --navi776-tc would undo what a vehicle preset sets on top of it.
    if (opts.tightCoupling && !VEHICLE_PRESETS.includes(opts.preset)) cmd.flag('--navi776-tc');
    if (opts.preset) cmd.flag('--preset', opts.preset);
    if (opts.attitude) cmd.output('--attitude-csv', `${stem(out)}.att.csv`);
    if (opts.attitude && opts.attitudeErrors) {
      for (const [flag, value] of attitudeErrorFlags(opts.preset)) cmd.flag(flag, ...(value === true ? [] : [value.join(',')]));
    }
    if (opts.attitude && opts.mountingPitch) cmd.flag('--attitude-mounting-pitch');
    if (opts.outageOutput) cmd.flag('--outage-output', OUTAGE_OUTPUT_S);
    const ratio = finite(opts.ratio);
    if (ratio !== null) cmd.flag('--ratio', ratio);
    if (elevation !== null) cmd.flag('--elevation-mask-deg', elevation);
    if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
    if (opts.baseEcef) {
      const xyz = opts.baseEcef.map(finite);
      if (xyz.length !== 3 || xyz.some((v) => v === null)) throw new Error('base ECEF needs X, Y and Z');
      cmd.flag('--base-ecef', ...xyz);
    }
    if (opts.kml) cmd.output('--kml', `${stem(out)}.kml`);
  } else if (mode.tool === 'gnss_fgo') {
    // Batch factor graph over the whole (or --max-epochs) span: code, TDCP
    // and DD carrier factors; real-data-fixed adds LAMBDA ambiguity fixing.
    cmd.input('--obs', opts.rover).input('--base', opts.base).input('--nav', opts.nav);
    cmd.output('--out', out);
    const preset = opts.fgoPreset || 'real-data-float';
    cmd.flag('--preset', preset);
    if (preset === 'real-data-fixed') {
      // The batch fix alone labels every epoch FIXED while the positions stay
      // float-level (docs/ppc_rtk_vs_gnss_imu_fusion.md, carrier-only Eigen
      // caveat): take the per-epoch conditional LAMBDA output instead, and
      // never report the batch label.
      cmd.flag('--epoch-lambda-fixed-output').flag('--report-batch-fix-as-float');
    }
    const ratio = finite(opts.ratio);
    if (ratio !== null) cmd.flag('--lambda-ratio-threshold', ratio);
    if (elevation !== null) cmd.flag('--min-elevation', elevation);
    if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
    cmd.output('--summary-json', `${stem(out)}_summary.json`);
  } else {
    cmd.input('--obs', opts.rover);
    if (opts.nav) cmd.input('--nav', opts.nav);
    const ratio = finite(opts.ratio);
    if (corrections === 'products') {
      if (opts.sp3) cmd.input('--sp3', opts.sp3);
      if (opts.clk) cmd.input('--clk', opts.clk);
      // Observable-specific code biases of the day (Bias-SINEX); they go
      // with the precise clocks.
      if (opts.dcb) {
        if (!(opts.sp3 && opts.clk)) throw new Error('Code biases (--dcb) need SP3 and CLK products');
        cmd.input('--dcb', opts.dcb);
      }
    } else if (corrections === 'madoca') {
      for (const name of l6e) cmd.input('--madoca-l6', name);
      for (const name of l6d) cmd.input('--madoca-l6d', name);
    } else if (corrections === 'has-idd') {
      // RTCM 10403.3 semantics: IODE-matched orbits, ephemerides from the
      // stream, Galileo I/NAV only, held code biases (docs/galileo_has.md).
      cmd.input('--ssr-rtcm', opts.hasIdd).flag('--ssr-rtcm-profile', 'has-idd');
    } else if (corrections === 'has-sis') {
      cmd.input('--has-pages', opts.hasPages).flag('--has-pages-format', opts.hasPagesFormat || 'cssrlib');
    } else if (corrections === 'b2b') {
      // The stream of the first BDS GEO in the log; BDS orbits refer to the
      // B-CNAV1 records of the NAV (docs/bds_ppp_b2b.md).
      cmd.input('--b2b', opts.b2bLog);
    } else {
      // A raw L6 log given as --ssr is decoded natively (Compact SSR) for
      // the CLAS OSR PPP-RTK filter.
      cmd.input('--ssr', opts.clasL6).flag('--clas-osr');
    }
    if (opts.antex) cmd.input('--antex', opts.antex);
    cmd.output('--out', out);
    cmd.flag(mode.pppMotion);
    if (opts.realtime) cmd.flag('--realtime');
    if (opts.combined) cmd.flag('--combined');
    if (elevation !== null) cmd.flag('--elevation-mask', elevation);
    if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
    if (corrections === 'madoca') {
      // L6D ionosphere applies only to the per-frequency (uncombined) filter.
      if (opts.enableAr || l6d.length) cmd.flag('--ar-method', 'per-freq');
      if (opts.enableAr) {
        cmd.flag('--enable-ar', '--ar-ratio-threshold', ratio ?? MADOCA_AR.ratio, ...MADOCA_AR.convergence);
      }
    } else if (corrections === 'products' && opts.enableAr) {
      cmd.flag('--enable-ar');
      if (ratio !== null) cmd.flag('--ar-ratio-threshold', ratio);
    }
    if (opts.kml) cmd.output('--kml', `${stem(out)}.kml`);
    cmd.output('--summary-json', `${stem(out)}_summary.json`);
  }
  cmd.extra(opts.extra, opts.workspaceNames);
  return cmd.result();
}

/**
 * RTCM3 / u-blox UBX -> RINEX (RTKCONV equivalent).
 * opts: { input, format: 'rtcm'|'ubx', gpsWeek, obsOut, navOut, limit, quiet, extra, workspaceNames }
 */
export function buildConvertCommand(opts) {
  if (!opts.input) throw new Error('choose an RTCM3 or UBX input file');
  if (!opts.obsOut && !opts.navOut) throw new Error('enable at least one RINEX output');
  const cmd = new Command('gnss_convert');
  cmd.input('--input', opts.input).flag('--format', opts.format);
  if (opts.format === 'rtcm') {
    const week = count(opts.gpsWeek, 'GPS week');
    if (week !== null) cmd.flag('--gps-week', week);
  }
  if (opts.obsOut) cmd.output('--obs-out', opts.obsOut);
  // UBX: decode RXM-SFRBX into multi-GNSS ephemerides; RTCM: 1019/1020/... messages.
  if (opts.navOut) cmd.output(opts.format === 'ubx' ? '--nav-rinex-out' : '--nav-out', opts.navOut);
  const limit = count(opts.limit, 'Limit');
  if (limit) cmd.flag('--limit', limit);
  if (opts.quiet) cmd.flag('--quiet');
  cmd.extra(opts.extra, opts.workspaceNames);
  return cmd.result();
}

/** Default RINEX output names for a converter input. */
export function defaultConvertNames(input) {
  const base = stem(input || 'converted');
  return { obsOut: `${base}.obs`, navOut: `${base}.nav` };
}

/**
 * Satellite azimuth / elevation / SNR / LLI per epoch for the observation
 * viewer (RTKPLOT observation / skyplot views).
 * opts: { obs, nav, minElevation, maxEpochs, receiverEcef: [x,y,z] | null, extra, workspaceNames }
 */
export function buildVisibilityCommand(opts) {
  if (!opts.obs) throw new Error('choose a RINEX observation file');
  if (!opts.nav) throw new Error('choose a RINEX navigation file');
  const base = stem(opts.obs);
  const cmd = new Command('gnss_visibility');
  cmd.input('--obs', opts.obs).input('--nav', opts.nav);
  cmd.output('--csv', `${base}_vis.csv`).output('--summary-json', `${base}_vis_summary.json`);
  const minElevation = finite(opts.minElevation);
  if (minElevation !== null) cmd.flag('--min-elevation-deg', minElevation);
  const maxEpochs = count(opts.maxEpochs, 'Max epochs');
  if (maxEpochs) cmd.flag('--max-epochs', maxEpochs);
  if (opts.receiverEcef) {
    const xyz = opts.receiverEcef.map(finite);
    if (xyz.length !== 3 || xyz.some((v) => v === null)) throw new Error('receiver ECEF needs X, Y and Z');
    cmd.flag('--receiver-ecef', ...xyz);
  }
  cmd.flag('--quiet');
  cmd.extra(opts.extra, opts.workspaceNames);
  return cmd.result();
}

/** RINEX header / record summary. opts: { files: [names], countRecords } */
export function buildInfoCommand(opts) {
  if (!opts.files || opts.files.length === 0) throw new Error('choose at least one RINEX file');
  const cmd = new Command('gnss_rinex_info');
  if (opts.countRecords) cmd.flag('--count-records');
  for (const name of opts.files) cmd.input(null, name);
  return cmd.result();
}

/**
 * Attitude from several antennas on one vehicle (docs/multi_antenna_attitude.md).
 * opts: { nav, antennas: [{ obs, place: [forward, left, up] in metres }], imu, rest, reflections: 'drop' (needs the IMU; `left` names its list), out, extra, workspaceNames }
 */
export function buildMultiAntennaCommand(opts) {
  const antennas = opts.antennas || [];
  if (!opts.nav) throw new Error('choose a RINEX navigation file');
  if (antennas.length < (opts.imu ? 2 : 3)) throw new Error('without an IMU at least three antennas are needed, with one at least two');
  const cmd = new Command('gnss_multi_antenna');
  cmd.input('--nav', opts.nav);
  const places = antennas.map(({ obs, place }) => {
    if (!obs) throw new Error('every antenna needs its observation file');
    const xyz = (place || []).map(finite);
    if (xyz.length !== 3 || xyz.some((v) => v === null)) throw new Error(`the place of ${obs} needs three numbers`);
    cmd.input('--obs', obs).flag('--antenna', xyz.join(','));
    return xyz;
  });
  if (new Set(antennas.map((a) => a.obs)).size !== antennas.length) throw new Error('two antennas have the same observation file');
  if (new Set(places.map(String)).size !== places.length) throw new Error('two antennas are at the same place');
  if (opts.imu) {
    cmd.input('--imu', opts.imu);
    const rest = finite(opts.rest);
    if (rest !== null) cmd.flag('--rest', rest);
  }
  if (opts.imuCheck) {
    if (!opts.imu || antennas.length < 3) throw new Error('doubting the IMU needs one, and at least three antennas');
    cmd.flag('--imu-check', 'on');
  }
  if (opts.reflections === 'drop') {
    if (!opts.imu) throw new Error('leaving out reflections needs an IMU');
    cmd.flag('--reflections', 'drop');
    if (opts.left) cmd.output('--reflections-out', opts.left);
  }
  cmd.output('--out', opts.out || 'attitude.csv');
  cmd.extra(opts.extra, opts.workspaceNames);
  return cmd.result();
}

// ---------------------------------------------------------------- canyon demo
// Urban canyon demo (docs/signal_simulation.md): simulate GPS L1 C/A I/Q in
// a street, track it with the software receiver, then solve with plain SPP
// and with map-aided ranging. The scene is the documented one: a receiver
// near Tokyo Station at the first epoch of the signal_sim nav fixture.
export const CANYON_SCENE = Object.freeze({
  lat: 35.6812, lon: 139.7671, height: 40, week: 2324, tow: 187199.5,
});

/**
 * The street centre-line point under the antenna: the receiver moved
 * `offsetM` to the left (the simulator's cross offset is positive to the
 * right of the street direction). Returns [latDeg, lonDeg, h].
 */
export function canyonCentreLine(scene, azimuthDeg, offsetM) {
  const az = azimuthDeg * Math.PI / 180;
  const lat = scene.lat * Math.PI / 180;
  const lon = scene.lon * Math.PI / 180;
  // right = (cos az, -sin az) in (east, north); centre = receiver - offset * right
  const e = -offsetM * Math.cos(az);
  const n = offsetM * Math.sin(az);
  const [x, y, z] = llhToEcef(scene.lat, scene.lon, scene.height);
  const dx = -Math.sin(lon) * e - Math.sin(lat) * Math.cos(lon) * n;
  const dy = Math.cos(lon) * e - Math.sin(lat) * Math.sin(lon) * n;
  const dz = Math.cos(lat) * n;
  const [cLat, cLon] = ecefToLlh(x + dx, y + dy, z + dz);
  return [cLat, cLon, scene.height];
}

const round = (v, digits) => Number(v.toFixed(digits));

/**
 * The four runs of the canyon demo.
 * opts: { nav, azimuth, halfWidth, height, offset, duration, cn0, seed,
 *         mapAzimuthError, mapWidthError, mapHeightError }
 * (map errors: degrees, and fractions of the true width / height).
 * Returns { sim, rx, spp, map }: commands as from the other builders.
 */
export function buildCanyonCommands(opts, scene = CANYON_SCENE) {
  if (!opts.nav) throw new Error('choose a RINEX navigation file');
  const num = (value, label, { min = -Infinity, max = Infinity } = {}) => {
    const v = Number(value);
    if (value === '' || value === null || value === undefined || !Number.isFinite(v) || v < min || v > max) throw new Error(`${label} must be a number in [${min}, ${max}]: ${value}`);
    return v;
  };
  const azimuth = num(opts.azimuth, 'Street azimuth', { min: 0, max: 360 });
  const halfWidth = num(opts.halfWidth, 'Half width', { min: 2, max: 50 });
  const height = num(opts.height, 'Building height', { min: 0, max: 300 });
  const offset = num(opts.offset ?? 0, 'Antenna offset', { min: -50, max: 50 });
  if (Math.abs(offset) >= halfWidth - 0.5) throw new Error('the antenna must stay at least 0.5 m from the walls');
  const duration = num(opts.duration ?? 3, 'Duration', { min: 0.5, max: 30 });
  const cn0 = num(opts.cn0 ?? 45, 'C/N0', { min: 20, max: 60 });
  const seed = count(opts.seed ?? 1, 'Seed') || 1;

  const sim = new Command('gnss_signal_sim');
  sim.input('--nav', opts.nav).output('--out', 'canyon.bin');
  sim.flag('--receiver-llh', scene.lat, scene.lon, scene.height);
  sim.flag('--gps-week', scene.week, '--tow', scene.tow, '--duration', duration, '--cn0', cn0, '--seed', seed);
  sim.flag('--urban-canyon', azimuth, halfWidth, height);
  if (offset !== 0) sim.flag('--canyon-cross-offset', offset);
  sim.output('--summary-json', 'canyon_sim.json');
  sim.flag('--quiet');

  const rx = new Command('gnss_signal_rx');
  rx.input('--iq', 'canyon.bin').flag('--gps-week', scene.week);
  rx.output('--obs-out', 'canyon.obs').flag('--interval', 0.5, '--quiet');

  const spp = new Command('gnss_spp');
  spp.input('--obs', 'canyon.obs').input('--nav', opts.nav).output('--out', 'canyon_spp.pos');
  spp.flag('--elevation-mask-deg', 5);

  const mapAz = ((azimuth + num(opts.mapAzimuthError ?? 0, 'Map azimuth error', { min: -90, max: 90 })) % 360 + 360) % 360;
  const mapWidth = halfWidth * (1 + num(opts.mapWidthError ?? 0, 'Map width error', { min: -0.9, max: 2 }));
  const mapHeight = height * (1 + num(opts.mapHeightError ?? 0, 'Map height error', { min: -1, max: 2 }));
  const centre = canyonCentreLine(scene, azimuth, offset);
  const map = new Command('gnss_spp');
  map.input('--obs', 'canyon.obs').input('--nav', opts.nav).output('--out', 'canyon_map.pos');
  map.flag('--elevation-mask-deg', 5);
  map.flag('--urban-canyon-map', round(centre[0], 9), round(centre[1], 9), centre[2],
    round(mapAz, 3), round(mapWidth, 3), round(mapHeight, 3));

  return { sim: sim.result(), rx: rx.result(), spp: spp.result(), map: map.result() };
}

/**
 * Satellites of a `gnss signal-sim --summary-json` file:
 * [{ prn, el, az, kind: 'LOS' | 'LOS+multipath' | 'NLOS' | 'blocked', excess }]
 */
export function parseCanyonSummary(text) {
  const json = JSON.parse(text);
  return (json.satellites || []).map((s) => ({
    prn: s.prn,
    el: s.elevation_deg,
    az: s.azimuth_deg,
    kind: s.propagation,
    excess: s.echo_excess_m,
  }));
}

// ---------------------------------------------------------------- visibility map
// Street-level GNSS visibility map (docs/city_visibility.md): line-of-sight
// satellites and PDOP over a grid around a place, past its LOD1 buildings,
// hour by hour. The places are the bundled city models (PLATEAU in Japan,
// tests/fixtures/plateau; OpenStreetMap elsewhere, tests/fixtures/osm), the
// satellites the bundled multi-GNSS ephemerides of 2024-07-23
// (tests/fixtures/sky_forecast) unless the user brings a NAV file.
export const SKY_NAV = 'sky_2024205.nav';
// demo: the street point prop.html opens on; route: the demo walk of its
// route mode (along open street from the demo point); drive: the example of
// simulator.html where route sees too few GPS satellites for a fix (a street
// with more open sky, OpenStreetMap roads in driving direction); tz: local time (hours
// from UTC) on that day, tzName its name; source: where the buildings come from.
const JAPAN = Object.freeze({ tz: 9, tzName: 'JST', source: 'plateau' });
export const SKY_SPOTS = Object.freeze({
  shibuya: { lat: 35.6595, lon: 139.7005, demo: [35.659949, 139.701219], route: [[35.659707, 139.702417], [35.659321, 139.701178], [35.661295, 139.701306]], file: 'city_shibuya.gml', ja: '渋谷スクランブル交差点', en: 'Shibuya Crossing', ...JAPAN },
  nishishinjuku: { lat: 35.69, lon: 139.694, demo: [35.689865, 139.695217], route: [[35.690959, 139.69617], [35.691183, 139.694872], [35.688547, 139.695562]], file: 'city_nishishinjuku.gml', ja: '西新宿 高層ビル街', en: 'Nishi-Shinjuku high-rises', ...JAPAN },
  marunouchi: { lat: 35.6812, lon: 139.765, demo: [35.681649, 139.763839], route: [[35.681804, 139.762637], [35.681438, 139.765477], [35.682479, 139.765134]], file: 'city_marunouchi.gml', ja: '東京駅 丸の内', en: 'Tokyo Station, Marunouchi', ...JAPAN },
  umeda: { lat: 34.7025, lon: 135.4959, demo: [34.702635, 135.497157], route: [[34.702621, 135.497143], [34.703515, 135.498023], [34.703953, 135.496826]], file: 'city_umeda.gml', ja: '大阪 梅田', en: 'Osaka Umeda', ...JAPAN },
  // OpenStreetMap buildings (scripts/signal/fetch_osm_area.py); summer time on 2024-07-23.
  midtown: { lat: 40.7553, lon: -73.9855, demo: [40.755659, -73.986449], route: [[40.754754, -73.987764], [40.754341, -73.986819], [40.756977, -73.986079]], drive: [[40.753500, -73.985082], [40.754842, -73.984118], [40.754639, -73.983634]], file: 'city_midtown.gml', ja: 'ニューヨーク ミッドタウン', en: 'New York, Midtown', tz: -4, tzName: 'EDT', source: 'osm' },
  cityoflondon: { lat: 51.5134, lon: -0.089, demo: [51.512861, -0.088783], route: [[51.513108, -0.088501], [51.512919, -0.089026], [51.512526, -0.087382]], file: 'city_cityoflondon.gml', ja: 'ロンドン シティ', en: 'London, the City', tz: 1, tzName: 'BST', source: 'osm' },
  central: { lat: 22.2819, lon: 114.158, demo: [22.281181, 114.158], route: [[22.28123, 114.158536], [22.280953, 114.157948], [22.281761, 114.158133]], drive: [[22.283133, 114.158319], [22.282815, 114.158809], [22.282575, 114.159309], [22.282260, 114.160055]], file: 'city_central.gml', ja: '香港 中環（セントラル）', en: 'Hong Kong, Central', tz: 8, tzName: 'HKT', source: 'osm' },
  rafflesplace: { lat: 1.284, lon: 103.8514, demo: [1.284135, 103.8514], route: [[1.284179, 103.851263], [1.283719, 103.852682], [1.283236, 103.852369]], drive: [[1.284027, 103.852782], [1.284497, 103.852954], [1.285065, 103.853096], [1.285158, 103.853087], [1.285199, 103.853066], [1.285237, 103.853024], [1.285417, 103.852465]], file: 'city_rafflesplace.gml', ja: 'シンガポール ラッフルズプレイス', en: 'Singapore, Raffles Place', tz: 8, tzName: 'SGT', source: 'osm' },
});

/**
 * gnss city-visibility over a bundled place.
 * opts: { spot, nav, radius, step, intervalMin, hours, start, mask, systems, antennaHeight, point: [lat, lon], paths }
 * Without `point`: the grid (`<spot>_sky.json`); with it: only that point's
 * skyline and satellites (`<spot>_point.json`), and with `paths` also every
 * satellite ray-traced (direct, wall reflections, blocked).
 */
export function buildCityVisibilityCommand(opts) {
  const spot = SKY_SPOTS[opts.spot];
  if (!spot) throw new Error(`unknown place: ${opts.spot}`);
  const nav = opts.nav || SKY_NAV;
  const num = (value, fallback, label, min, max) => {
    const v = finite(value);
    const n = v === null ? fallback : v;
    if (n < min || n > max) throw new Error(`${label} must be in [${min}, ${max}]: ${value}`);
    return n;
  };
  const cmd = new Command('gnss_city_visibility');
  cmd.input('--nav', nav).input('--city-model', spot.file).flag('--center', spot.lat, spot.lon);
  cmd.flag('--radius', num(opts.radius, 250, 'Radius', 10, 250));
  cmd.flag('--step', num(opts.step, 5, 'Grid step', 2, 50));
  const mask = num(opts.mask, 10, 'Elevation mask', 0, 60);
  if (mask !== 10) cmd.flag('--elevation-mask-deg', mask);
  const height = num(opts.antennaHeight, 1.5, 'Antenna height', 0, 100);
  if (height !== 1.5) cmd.flag('--antenna-height', height);
  const systems = (opts.systems || 'GRECJ').toUpperCase();
  if (!/^[GRECJ]+$/.test(systems)) throw new Error(`systems must be letters among G R E C J: ${opts.systems}`);
  if (systems !== 'GRECJ') cmd.flag('--systems', systems);
  if (opts.start) {
    if (!/^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}$/.test(opts.start)) throw new Error(`start must be YYYY-MM-DDTHH:MM (UTC): ${opts.start}`);
    cmd.flag('--start', opts.start);
  }
  const hours = num(opts.hours, 24, 'Hours', 1, 48);
  if (hours !== 24) cmd.flag('--hours', hours);
  const interval = num(opts.intervalMin, 60, 'Interval', 5, 240);
  if (interval !== 60) cmd.flag('--interval-min', interval);
  if (opts.point) {
    const [lat, lon] = opts.point.map(Number);
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) throw new Error('point needs a latitude and a longitude');
    cmd.flag('--point', Number(lat.toFixed(7)), Number(lon.toFixed(7))).output('--point-json', `${opts.spot}_point.json`);
    if (opts.paths) cmd.flag('--paths');
  } else {
    cmd.output('--out', `${opts.spot}_sky.json`);
  }
  cmd.flag('--quiet');
  return cmd.result();
}

/**
 * Points every `step` metres along a route of [lat, lon] vertices, both ends
 * included (a flat-earth frame at the first vertex: routes are a few hundred
 * metres long). Returns [[lat, lon]].
 */
export function densifyRoute(route, step = 2) {
  if (!Array.isArray(route) || route.length < 2) throw new Error('a route needs at least two points');
  const pts = route.map((p) => p.map(Number));
  if (pts.some(([lat, lon]) => !Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180)) {
    throw new Error('route points need a latitude and a longitude');
  }
  const [lat0, lon0] = pts[0];
  const mLat = 111320;
  const mLon = 111320 * Math.cos((lat0 * Math.PI) / 180);
  const out = [pts[0]];
  for (let i = 1; i < pts.length; i += 1) {
    const [a, b] = [pts[i - 1], pts[i]];
    const length = Math.hypot((b[0] - a[0]) * mLat, (b[1] - a[1]) * mLon);
    const n = Math.max(1, Math.round(length / step));
    for (let j = 1; j <= n; j += 1) out.push([a[0] + ((b[0] - a[0]) * j) / n, a[1] + ((b[1] - a[1]) * j) / n]);
  }
  return out;
}

/**
 * gnss city-visibility along a route through a bundled place: every
 * satellite ray-traced at every point (`--track-csv` / `--track-json`) at one
 * time, `start` (UTC, YYYY-MM-DDTHH:MM). The grid's centre and radius, so the
 * points share the local frame of `<spot>_sky.json`.
 * opts: { spot, route: [[lat, lon]], start, step (m between points), nav }
 * Returns { command, csvName, csv }: write `csv` to `csvName` before running.
 */
export function buildCityTrackCommand(opts) {
  const spot = SKY_SPOTS[opts.spot];
  if (!spot) throw new Error(`unknown place: ${opts.spot}`);
  const step = finite(opts.step) ?? 2;
  if (step < 0.5 || step > 50) throw new Error(`step must be in [0.5, 50] m: ${opts.step}`);
  const points = densifyRoute(opts.route, step);
  if (points.length > 5000) throw new Error('the route is too long');
  if (!/^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}$/.test(opts.start || '')) throw new Error(`start must be YYYY-MM-DDTHH:MM (UTC): ${opts.start}`);
  const csvName = `${opts.spot}_track.csv`;
  const csv = `${points.map(([lat, lon]) => `${lat.toFixed(7)},${lon.toFixed(7)}`).join('\n')}\n`;
  const cmd = new Command('gnss_city_visibility');
  cmd.input('--nav', opts.nav || SKY_NAV).input('--city-model', spot.file).flag('--center', spot.lat, spot.lon);
  cmd.flag('--radius', 250).flag('--start', opts.start).flag('--hours', 1);
  cmd.input('--track-csv', csvName).output('--track-json', `${opts.spot}_track.json`).flag('--quiet');
  return { command: cmd.result(), csvName, csv };
}

// ---------------------------------------------------------------- propagation
// Radio propagation page (prop.html, docs/city_propagation.md): the signal
// level check at one street point of a SKY_SPOTS city model. GPS L1 C/A I/Q
// ray-traced through the PLATEAU buildings (gnss signal-sim --city-model),
// received, then SPP and 3D-map-aided SPP against the same model.

/**
 * opts: { spot, nav, lat, lon, height (antenna, ellipsoidal m), week, tow
 * (GPS, a 6 s subframe boundary + 0.5 s is aligned by the caller), duration, cn0, seed }
 * Returns { sim, rx, spp, map }.
 */
export function buildPropagationCommands(opts) {
  const spot = SKY_SPOTS[opts.spot];
  if (!spot) throw new Error(`unknown place: ${opts.spot}`);
  const nav = opts.nav || SKY_NAV;
  const num = (value, fallback, label, min, max) => {
    const v = finite(value);
    const n = v === null ? fallback : v;
    if (n < min || n > max) throw new Error(`${label} must be in [${min}, ${max}]: ${value}`);
    return n;
  };
  const lat = num(opts.lat, null, 'Latitude', -90, 90);
  const lon = num(opts.lon, null, 'Longitude', -180, 180);
  const height = num(opts.height, null, 'Antenna height', -500, 9000);
  if (lat === null || lon === null || height === null) throw new Error('choose a street point');
  const week = count(opts.week, 'GPS week');
  const tow = num(opts.tow, null, 'TOW', 0, 604800);
  if (!week || tow === null) throw new Error('choose a time');
  const duration = num(opts.duration, 3, 'Duration', 1.5, 10);
  const cn0 = num(opts.cn0, 45, 'C/N0', 30, 55);
  const seed = count(opts.seed ?? 1, 'Seed') || 1;
  const llh = [Number(lat.toFixed(7)), Number(lon.toFixed(7)), round(height, 3)];

  const sim = new Command('gnss_signal_sim');
  sim.input('--nav', nav).output('--out', 'prop.bin');
  sim.flag('--receiver-llh', ...llh);
  sim.flag('--gps-week', week, '--tow', tow, '--duration', duration, '--cn0', cn0, '--seed', seed);
  sim.input('--city-model', spot.file);
  sim.output('--summary-json', 'prop_sim.json');
  sim.flag('--quiet');

  const rx = new Command('gnss_signal_rx');
  rx.input('--iq', 'prop.bin').flag('--gps-week', week);
  rx.output('--obs-out', 'prop.obs').flag('--interval', 0.5, '--quiet');

  const spp = new Command('gnss_spp');
  spp.input('--obs', 'prop.obs').input('--nav', nav).output('--out', 'prop_spp.pos');
  spp.flag('--elevation-mask-deg', 5);

  const map = new Command('gnss_spp');
  map.input('--obs', 'prop.obs').input('--nav', nav).output('--out', 'prop_map.pos');
  map.flag('--elevation-mask-deg', 5);
  map.input('--city-model', spot.file).flag(...llh);
  return { sim: sim.result(), rx: rx.result(), spp: spp.result(), map: map.result() };
}

// ---------------------------------------------------------------- simulator
// Drive data maker (simulator.html, docs/signal_simulation.md#in-the-browser):
// GPS and QZSS L1 C/A and Galileo E1 I/Q of a receiver driven along a route through a SKY_SPOTS city
// model, then the software receiver (RINEX) and SPP.
export const SIM_INTERFERENCE = Object.freeze(['cw', 'chirp', 'noise', 'spoof']);
export const SIM_MAX_SECONDS = 45; // the receiver holds the whole capture in memory
export const SIM_SAMPLE_RATE_HZ = 2048000;
export const SIM_INTERVAL_S = 0.5; // between the epochs of the receiver
export const SIM_RTK_TRIES = 16;
const SIM_RTK_JAM_TRIES = 8;
export const SIM_BASE_M = 1000; // from the start of the route to the RTK base station
const runFiles = (stem) => Array.from({ length: SIM_RTK_TRIES }, (_, i) => `${stem}_${i + 1}.obs`); // of --obs-runs
/** What RTK receivers with one, two and three frequencies receive (gnss signal-sim --obs-bands). */
export const SIM_RTK_BANDS = Object.freeze(['L1', 'L1,L2', 'L1,L2,L5']);

/**
 * opts: { spot, points: [[lat, lon, ellipsoidal height]] along the route,
 * week, tow, speed (m/s), seconds (at most), interference ('' or
 * SIM_INTERFERENCE), jamJs (dB), prns (satellites above the horizon, 5 or
 * 'G05', 'J02' or 'E11', so that the receiver need not search for the others),
 * qzss, galileo, beidou (add those satellites), openSky (no buildings), rtk
 * (also a base station), iq (make the I/Q samples too), nav, cn0, seed }
 * Returns { csvName, csv, duration, sim, rx, spp, map, rtk }: write `csv` to
 * `csvName` before running. Without opts.iq and interference, sim writes the
 * observations at once and rx is null; with either, sim writes I/Q samples
 * and rx receives them. map: the same observations positioned with the
 * city model (3D-map-aided particle filter); null with a spoofer, whose signals
 * no building reflects. rtk: { base, levels: [{ bands, rover, solves }] }, a
 * base station and, for each of SIM_RTK_BANDS (with a jammer on L1 only the
 * first), SIM_RTK_TRIES runs of RTK, each on observations with other noise
 * (with a jammer rover is null, and SIM_RTK_JAM_TRIES runs each start an epoch
 * later than the last on sim.obs); null without opts.rtk and with a spoofer.
 */
export function buildSimulatorCommands(opts) {
  const spot = SKY_SPOTS[opts.spot];
  if (!spot) throw new Error(`unknown place: ${opts.spot}`);
  const nav = opts.nav || SKY_NAV;
  const num = (value, fallback, label, min, max) => {
    const v = finite(value);
    const n = v === null ? fallback : v;
    if (n < min || n > max) throw new Error(`${label} must be in [${min}, ${max}]: ${value}`);
    return n;
  };
  const points = (opts.points || []).map((p) => p.map(Number));
  if (points.length < 2 || points.some((p) => p.length !== 3 || !p.every(Number.isFinite))) {
    throw new Error('a route needs at least two points with heights');
  }
  const week = count(opts.week, 'GPS week');
  const tow = num(opts.tow, null, 'TOW', 0, 604800);
  if (!week || tow === null) throw new Error('choose a time');
  const speed = num(opts.speed, 10, 'Speed', 0.5, 40);
  const seconds = num(opts.seconds, 20, 'Length', 3, SIM_MAX_SECONDS);
  const interference = opts.interference || '';
  if (interference && !SIM_INTERFERENCE.includes(interference)) throw new Error(`unknown interference: ${interference}`);

  const mLat = 111320;
  const mLon = mLat * Math.cos((points[0][0] * Math.PI) / 180);
  const length = points.slice(1).reduce((sum, p, i) => sum
    + Math.hypot((p[0] - points[i][0]) * mLat, (p[1] - points[i][1]) * mLon, p[2] - points[i][2]), 0);
  // A little under the whole route: the tool measures its length in ECEF.
  const duration = Math.min(seconds, Math.floor((length / speed) * 9.9) / 10);
  if (duration < 3) throw new Error('the route is too short');

  const csvName = 'sim_route.csv';
  const csv = `${points.map(([lat, lon, h]) => `${lat.toFixed(7)},${lon.toFixed(7)},${h.toFixed(2)}`).join('\n')}\n`;
  const iq = Boolean(opts.iq || interference);
  const systems = [...(opts.qzss ? ['--qzss'] : []), ...(opts.galileo ? ['--galileo'] : []), ...(opts.beidou ? ['--beidou'] : [])];
  // The drive as I/Q samples (bands null), or as observations of a receiver of these bands.
  const driveCommand = (bands, name, written) => {
    const cmd = new Command('gnss_signal_sim');
    cmd.input('--nav', nav).output(bands ? '--obs-out' : '--out', name, written);
    if (bands) cmd.flag('--obs-bands', bands, '--obs-interval', SIM_INTERVAL_S);
    if (written) cmd.flag('--obs-runs', written.length);
    cmd.input('--track', csvName).flag('--track-speed', round(speed, 3), '--duration', duration, '--gps-week', week, '--tow', tow);
    cmd.flag('--cn0', num(opts.cn0, 45, 'C/N0', 30, 55), '--seed', count(opts.seed ?? 1, 'Seed') || 1);
    if (!opts.openSky) cmd.input('--city-model', spot.file);
    return cmd.flag(...systems);
  };
  const sim = iq ? driveCommand(null, 'sim.bin') : driveCommand(SIM_RTK_BANDS[0], 'sim.obs');
  if (interference === 'spoof') {
    sim.flag('--spoof-offset', 0, 300, 0, '--spoof-cn0', 55);
  } else if (interference) {
    sim.flag('--jam', interference, '--jam-js', num(opts.jamJs, 40, 'J/S', 0, 80));
    if (interference === 'cw') sim.flag('--jam-offset-hz', 100000);
    sim.flag('--agc');
  }
  sim.output('--truth-csv', 'sim_truth.csv').output('--summary-json', 'sim_summary.json').flag('--quiet');

  const rx = new Command('gnss_signal_rx');
  rx.input('--iq', 'sim.bin').flag('--gps-week', week, '--reacquire');
  // J06: no usable C/A code. BeiDou: only the BDS-3 MEO and IGSO satellites send B1C.
  const b1c = /^C(19|[2-4]\d|50)$/;
  const prns = (opts.prns || []).map(String).filter((v) => (opts.qzss ? v !== 'J06' : v[0] !== 'J') && (opts.galileo || v[0] !== 'E')
    && (v[0] !== 'C' || (opts.beidou && b1c.test(v))));
  if (prns.some((v) => !b1c.test(v) && !/^(G?(0?[1-9]|[12]\d|3[0-2])|J0[1-9]|E(0[1-9]|[12]\d|3[0-6]))$/.test(v))) throw new Error(`unknown PRN in ${prns}`);
  if (prns.length) rx.flag('--prns', prns.join(','));
  else rx.flag(...(opts.qzss ? ['--qzss'] : []), ...(opts.galileo ? ['--galileo'] : []), ...(opts.beidou ? ['--beidou'] : []));
  rx.output('--obs-out', 'sim.obs').flag('--interval', SIM_INTERVAL_S, '--quiet');

  const spp = new Command('gnss_spp');
  spp.input('--obs', 'sim.obs').input('--nav', nav).output('--out', 'sim.pos').flag('--elevation-mask-deg', 5, '--joint-fde', 4);

  // --city-terrain: the antenna 1.5 m above the ground, as in the route, instead
  // of the given height.
  const map = new Command('gnss_spp');
  map.input('--obs', 'sim.obs').input('--nav', nav).output('--out', 'sim_map.pos').flag('--elevation-mask-deg', 5, '--joint-fde', 4);
  map.input('--city-model', spot.file).flag(spot.lat, spot.lon, round(points[0][2], 2)).flag('--city-filter', '--city-terrain', 1.5);
  if (opts.qzss || opts.galileo || opts.beidou) map.flag('--city-multi-gnss');

  // RTK: a base station SIM_BASE_M north of the start, 30 m up, with a clear
  // sky, a good antenna (50 dB-Hz), no interference, its own noise and all bands.
  let rtk = null;
  if (opts.rtk && interference !== 'spoof') {
    const at = [round(points[0][0] + SIM_BASE_M / mLat, 7), round(points[0][1], 7), round(points[0][2] + 30, 2)];
    const baseSim = new Command('gnss_signal_sim');
    baseSim.input('--nav', nav).output('--obs-out', 'base.obs', runFiles('base'));
    baseSim.flag('--obs-bands', SIM_RTK_BANDS.at(-1), '--obs-interval', SIM_INTERVAL_S, '--obs-runs', SIM_RTK_TRIES);
    baseSim.flag('--receiver-llh', ...at, '--duration', duration, '--gps-week', week, '--tow', tow, '--cn0', 50, '--seed', 1001, ...systems, '--quiet');
    // The jammers are on L1, and only the I/Q has them.
    const levels = (interference ? SIM_RTK_BANDS.slice(0, 1) : SIM_RTK_BANDS).map((bands, level) => {
      const stem = `rover${level + 1}`;
      // Whether one run fixes is partly luck, so there are several.
      const solves = Array.from({ length: interference ? SIM_RTK_JAM_TRIES : SIM_RTK_TRIES }, (_, i) => {
        const solve = new Command('gnss_solve');
        solve.input('--rover', interference ? 'sim.obs' : runFiles(stem)[i]).input('--base', runFiles('base')[i]).input('--nav', nav).output('--out', `sim_rtk${level + 1}_${i + 1}.pos`).flag('--no-kml');
        solve.flag('--mode', 'kinematic', '--preset', 'robot', '--elevation-mask-deg', 10, '--base-ecef', ...llhToEcef(...at).map((v) => round(v, 4)));
        if (i && interference) solve.flag('--skip-epochs', i);
        return solve.result();
      });
      return { bands, rover: interference ? null : driveCommand(bands, `${stem}.obs`, runFiles(stem)).flag('--quiet').result(), solves };
    });
    rtk = { base: baseSim.result(), levels };
  }
  return {
    csvName, csv, duration, sim: sim.result(), rx: iq ? rx.result() : null, spp: spp.result(), map: interference === 'spoof' || opts.openSky ? null : map.result(), rtk,
  };
}

/**
 * SigMF metadata (https://sigmf.org) of the capture of buildSimulatorCommands,
 * so that software that reads SigMF opens it without settings.
 * utc: ISO time of the first sample.
 */
export function sigmfMeta({ description, utc }) {
  return {
    global: {
      'core:datatype': 'ci8',
      'core:sample_rate': SIM_SAMPLE_RATE_HZ,
      'core:version': '1.0.0',
      'core:num_channels': 1,
      'core:recorder': 'libgnss++ gnss signal-sim',
      'core:description': description,
    },
    captures: [{ 'core:sample_start': 0, 'core:frequency': 1575420000, 'core:datetime': utc }],
    annotations: [],
  };
}

/// Seconds of signal in which every satellite's orbit has been sent once.
export const SIM_ORBIT_SECONDS = 36;

/// Configuration for GNSS-SDR (gnss-sdr.org), an independent open-source
/// receiver, that positions with the samples alone. It has no QZSS and no B1C.
export function gnssSdrConfig({ fileName, galileo }) {
  const entries = [
    ['GNSS-SDR.internal_fs_sps', SIM_SAMPLE_RATE_HZ],
    ['SignalSource.implementation', 'File_Signal_Source'],
    ['SignalSource.filename', fileName],
    ['SignalSource.item_type', 'ibyte'],
    ['SignalSource.sampling_frequency', SIM_SAMPLE_RATE_HZ],
    ['SignalSource.samples', 0],
    ['SignalConditioner.implementation', 'Signal_Conditioner'],
    ['DataTypeAdapter.implementation', 'Ibyte_To_Complex'],
    ['InputFilter.implementation', 'Pass_Through'],
    ['InputFilter.item_type', 'gr_complex'],
    ['Resampler.implementation', 'Pass_Through'],
    ['Resampler.item_type', 'gr_complex'],
    ['Channels_1C.count', 10],
    ...(galileo ? [['Channels_1B.count', 9]] : []),
    ['Channels.in_acquisition', 1],
    ['Acquisition_1C.implementation', 'GPS_L1_CA_PCPS_Acquisition'],
    ['Acquisition_1C.item_type', 'gr_complex'],
    ['Acquisition_1C.pfa', 0.0001],
    ['Acquisition_1C.doppler_max', 5000],
    ['Acquisition_1C.doppler_step', 250],
    ['Tracking_1C.implementation', 'GPS_L1_CA_DLL_PLL_Tracking'],
    ['Tracking_1C.item_type', 'gr_complex'],
    ['Tracking_1C.pll_bw_hz', 35],
    ['Tracking_1C.dll_bw_hz', 2],
    ['TelemetryDecoder_1C.implementation', 'GPS_L1_CA_Telemetry_Decoder'],
    ...(galileo ? [
      ['Acquisition_1B.implementation', 'Galileo_E1_PCPS_Ambiguous_Acquisition'],
      ['Acquisition_1B.item_type', 'gr_complex'],
      ['Acquisition_1B.pfa', 0.0001],
      ['Acquisition_1B.doppler_max', 5000],
      ['Acquisition_1B.doppler_step', 125],
      ['Tracking_1B.implementation', 'Galileo_E1_DLL_PLL_VEML_Tracking'],
      ['Tracking_1B.item_type', 'gr_complex'],
      ['Tracking_1B.track_pilot', true],
      ['Tracking_1B.pll_bw_hz', 15],
      ['Tracking_1B.dll_bw_hz', 2],
      ['TelemetryDecoder_1B.implementation', 'Galileo_E1B_Telemetry_Decoder'],
    ] : []),
    ['Observables.implementation', 'Hybrid_Observables'],
    ['PVT.implementation', 'RTKLIB_PVT'],
    ['PVT.positioning_mode', 'Single'],
    ['PVT.iono_model', 'Broadcast'],
    ['PVT.trop_model', 'Saastamoinen'],
    ['PVT.output_rate_ms', 100],
    ['PVT.display_rate_ms', 1000],
  ];
  return `; gnss-sdr --config_file=<this file>, in the folder of the samples\n[GNSS-SDR]\n${entries.map((e) => e.join('=')).join('\n')}\n`;
}

// ---------------------------------------------------------------- spoofing demo
// GPS spoofing demo (docs/spoofing.md): the receiver of the canyon scene
// (Tokyo Station) under the open sky; a spoofer sends every satellite's
// signal as seen from a fake place, then the software receiver tracks the
// capture, runs its spoofing checks, and SPP gives the position.
export const SPOOF_SCENE = CANYON_SCENE;
export const SPOOF_TARGETS = Object.freeze({
  tower: { lat: 35.6586, lon: 139.7454, height: 40, ja: '東京タワー', en: 'Tokyo Tower' },
  haneda: { lat: 35.5494, lon: 139.7798, height: 10, ja: '羽田空港', en: 'Haneda Airport' },
  bay: { lat: 35.42, lon: 139.86, height: 0, ja: '東京湾の海上', en: 'Out in Tokyo Bay' },
  fuji: { lat: 35.3606, lon: 138.7274, height: 3776, ja: '富士山頂', en: 'The summit of Mt Fuji' },
});

// Targets for a receiver anywhere (the visitor's own position): offsets
// [east, north, up] in metres from where the receiver really is.
export const SPOOF_OFFSETS = Object.freeze({
  n300: { offset: [0, 300, 0], ja: '北へ 300 m', en: '300 m north' },
  e3k: { offset: [3000, 0, 0], ja: '東へ 3 km', en: '3 km east' },
  s30k: { offset: [0, -30000, 0], ja: '南へ 30 km', en: '30 km south' },
  w300k: { offset: [-300000, 0, 0], ja: '西へ 300 km', en: '300 km west' },
});

/**
 * The spoofing scene at any place: the receiver at [lat, lon, height] at
 * the time of day of `date` (UTC) on 2024-07-23, the day the bundled
 * multi-GNSS ephemerides (SKY_NAV) cover. Whole hours from 01:00 UTC; the
 * capture starts 0.5 s before the 6 s subframe boundary the receiver needs.
 */
export function spoofSceneAt(lat, lon, height, date = new Date()) {
  const la = finite(lat);
  const lo = finite(lon);
  if (la === null || la < -90 || la > 90 || lo === null || lo < -180 || lo > 180) {
    throw new Error(`not a position: ${lat}, ${lon}`);
  }
  const h = Math.min(9000, Math.max(-500, finite(height) ?? 0));
  const hour = Math.max(1, date.getUTCHours());
  return Object.freeze({
    lat: Number(la.toFixed(6)), lon: Number(lo.toFixed(6)), height: Math.round(h),
    week: 2324, tow: 3600 * hour + 18 + 2 * 86400 - 0.5, hour, nav: SKY_NAV,
  });
}

/**
 * The spoofing demo in a street of a bundled city (SKY_SPOTS): the street at
 * its demo point, ray-traced like prop.html. `grid` gives the building
 * outlines around it (`spoof_city.json`), `point` the antenna height and
 * every satellite's path at each hour (`spoof_point.json`).
 */
export function buildSpoofCityCommands(spotKey, nav = SKY_NAV) {
  const spot = SKY_SPOTS[spotKey];
  if (!spot) throw new Error(`unknown place: ${spotKey}`);
  const [lat, lon] = spot.demo;
  const grid = new Command('gnss_city_visibility');
  grid.input('--nav', nav).input('--city-model', spot.file).flag('--center', lat, lon);
  grid.flag('--radius', 160, '--step', 50, '--hours', 1).output('--out', 'spoof_city.json').flag('--quiet');
  const point = new Command('gnss_city_visibility');
  point.input('--nav', nav).input('--city-model', spot.file).flag('--center', lat, lon, '--radius', 160);
  point.flag('--point', lat, lon).output('--point-json', 'spoof_point.json').flag('--paths', '--quiet');
  return { grid: grid.result(), point: point.result() };
}

/**
 * The receiver of the city spoofing demo: the street point of
 * `gnss city-visibility --point-json` (`point`) at its time step `k`
 * (13:00 local on the page), its real signals through the city model.
 */
export function spoofSceneInCity(spotKey, point, k) {
  const spot = SKY_SPOTS[spotKey];
  if (!spot) throw new Error(`unknown place: ${spotKey}`);
  const time = point.times[k];
  if (!time) throw new Error(`no time step ${k}`);
  return Object.freeze({
    lat: point.lat, lon: point.lon, height: round(point.antenna_up_m, 3),
    week: time.week, tow: time.tow - 0.5, nav: SKY_NAV, city: spot.file, spot: spotKey,
  });
}

export const JAMMERS = Object.freeze(['cw', 'chirp', 'noise']);

/**
 * opts: { nav, attack, target, spoofCn0, spoofOnly, jam, jamJs, notch, cn0, elevationLoss, duration, seed }
 * `jam` names a jammer of JAMMERS ('' for none) at J/S `jamJs` dB; `notch`
 * turns on the receiver's notch.
 * scene: where and when the receiver is ({ lat, lon, height, week, tow }),
 * and with `city` the city model its real signals go through.
 * `target` names SPOOF_TARGETS (a fixed place) or SPOOF_OFFSETS (an offset
 * from the receiver). Returns { sim, rx, spp }.
 */
export function buildSpoofCommands(opts, scene = SPOOF_SCENE) {
  if (!opts.nav) throw new Error('choose a RINEX navigation file');
  const num = (value, fallback, label, min, max) => {
    const v = finite(value);
    const n = v === null ? fallback : v;
    if (n < min || n > max) throw new Error(`${label} must be in [${min}, ${max}]: ${value}`);
    return n;
  };
  const cn0 = num(opts.cn0, 45, 'C/N0', 30, 55);
  const loss = num(opts.elevationLoss, 10, 'Elevation loss', 0, 20);
  const duration = num(opts.duration, 3, 'Duration', 1.5, 10);
  const seed = count(opts.seed ?? 1, 'Seed') || 1;

  const sim = new Command('gnss_signal_sim');
  sim.input('--nav', opts.nav).output('--out', 'spoof.bin');
  sim.flag('--receiver-llh', scene.lat, scene.lon, scene.height);
  sim.flag('--gps-week', scene.week, '--tow', scene.tow, '--duration', duration, '--cn0', cn0, '--seed', seed);
  if (loss) sim.flag('--cn0-elevation-loss', loss);
  if (scene.city) sim.input('--city-model', scene.city);
  if (opts.attack) {
    const target = SPOOF_TARGETS[opts.target];
    const offset = SPOOF_OFFSETS[opts.target];
    if (target) sim.flag('--spoof-llh', target.lat, target.lon, target.height);
    else if (offset) sim.flag('--spoof-offset', ...offset.offset);
    else throw new Error(`unknown spoofing target: ${opts.target}`);
    sim.flag('--spoof-cn0', num(opts.spoofCn0, 50, 'Spoofer C/N0', 40, 65));
    if (opts.spoofOnly) sim.flag('--spoof-only');
  }
  if (opts.jam) {
    if (!JAMMERS.includes(opts.jam)) throw new Error(`unknown jammer: ${opts.jam}`);
    sim.flag('--jam', opts.jam, '--jam-js', num(opts.jamJs, 40, 'J/S', 0, 80));
    // Off the centre of L1, where the line in the spectrum is easier to see.
    if (opts.jam === 'cw') sim.flag('--jam-offset-hz', 100000);
    sim.flag('--agc');
  }
  sim.output('--summary-json', 'spoof_sim.json');
  sim.flag('--quiet');

  const rx = new Command('gnss_signal_rx');
  rx.input('--iq', 'spoof.bin').flag('--gps-week', scene.week);
  rx.output('--obs-out', 'spoof.obs').flag('--interval', 0.5);
  rx.output('--summary-json', 'spoof_rx.json').output('--acq-profile-json', 'spoof_acq.json');
  if (opts.jam) {
    rx.output('--spectrum-json', 'spoof_spectrum.json');
    if (opts.notch) rx.flag('--notch');
  }
  rx.flag('--quiet');

  const spp = new Command('gnss_spp');
  spp.input('--obs', 'spoof.obs').input('--nav', opts.nav).output('--out', 'spoof_spp.pos');
  spp.flag('--elevation-mask-deg', 5);
  return { sim: sim.result(), rx: rx.result(), spp: spp.result() };
}
