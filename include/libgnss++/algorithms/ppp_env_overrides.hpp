#pragma once

#include <string>

namespace libgnss {

struct PPPEnvOverrides {
    // GNSS_PPP_MADOCA_BIAS_SUBTRACT: subtract MADOCA SSR code/phase biases
    // instead of adding them. Default false.
    bool madoca_bias_subtract = false;
    // GNSS_PPP_MADOCA_ALLOW_PARTIAL_SSR: accept incomplete MADOCA SSR epochs
    // when set exactly to "1". Default false.
    bool madoca_allow_partial_ssr = false;
    // GNSS_PPP_REQUIRE_SSR_ORBIT: drop satellites missing SSR orbit
    // corrections when set to a value whose first char is not '0'. Default false.
    bool require_ssr_orbit = false;
    // GNSS_PPP_STATIC_ANCHOR_BLEND: override static anchor blend fraction;
    // values outside [0,1] are ignored at use sites. Default -1.0 (inactive).
    double static_anchor_blend = -1.0;
    // GNSS_PPP_MADOCA_EARLY_WINDOW: enable coherent MADOCA bridge-convergence
    // parity defaults unless set exactly to "0". Default true.
    bool madoca_early_window = true;
    // GNSS_PPP_MADOCA_SPIKE_GUARD: reject implausible converged static update
    // jumps in coherent MADOCA unless set exactly to "0". Default true. Retained
    // as the safety-net backstop after the #145 boundary guard was retired in
    // favor of default-on POSTFIT_COMMIT.
    bool madoca_spike_guard = true;
    // GNSS_PPP_MADOCA_POSTFIT_COMMIT: RTKLIB/MADOCALIB-style postfit validation
    // with commit-on-success semantics for coherent MADOCA. Default true; set
    // exactly to "0" to opt out (raw accumulate-iterations behavior, retained
    // for bit-exact debugging — note the retired #145 boundary guard no longer
    // backstops the opt-out path, only the #144 spike guard remains).
    bool madoca_postfit_commit = true;
    // GNSS_PPP_MADOCA_POSTFIT_SHADOW: path for native MADOCA postfit
    // residual/statistic shadow dump. Empty disables it.
    std::string madoca_postfit_shadow_path;
    // GNSS_PPP_ESTIMATE_ISB: comma/space-style spec parsed by substring
    // checks for "gal", "qzs", "bds", "all", or exact "1". Defaults false.
    bool estimate_isb_all = false;
    bool estimate_isb_gal = false;
    bool estimate_isb_qzs = false;
    bool estimate_isb_bds = false;
    // GNSS_PPP_ISB_PROCESS_NOISE: ISB random-walk process noise in m^2/s.
    // Default 1e-6.
    double isb_process_noise = 1e-6;
    // GNSS_PPP_INIT_IONO_VAR: initial ionosphere variance override; used only
    // when > 0. Default 0.0 (inactive).
    double init_iono_var = 0.0;
    // GNSS_PPP_QZSS_CODE_ONLY: force QZSS code-only rows when set to a value
    // whose first char is not '0'. Default false.
    bool qzss_code_only = false;
    // GNSS_PPP_QZSS_PREFER_L1L: prefer QZSS L1L/L1X RINEX observations when
    // set to a value whose first char is not '0'. Default false.
    bool qzss_prefer_l1l = false;
    // GNSS_PPP_QZSS_PREFER_L1L presence bit so apps can preserve "env exists"
    // semantics when applying explicit reader defaults. Default false.
    bool qzss_prefer_l1l_present = false;
    // GNSS_PPP_QZSS_SSR_PRN_FIX / GNSS_PPP_DISABLE_QZSS_SSR_PRN_FIX: normalize
    // QZSS SSR PRNs unless the legacy var is exactly "0" or disable is exactly
    // "1". Default true.
    bool qzss_ssr_prn_fix = true;
    // GNSS_PPP_MADOCA_QZSS_CLOCK: allow default QZSS ISB clock in coherent
    // MADOCA unless set exactly to "0". Default true.
    bool madoca_qzss_clock = true;
    // GNSS_PPP_MADOCA_QZSS_PHASE: allow QZSS phase rows in coherent MADOCA.
    // Default true for MADOCALIB parity; set exactly to "0" to opt out.
    bool madoca_qzss_phase = true;
    // GNSS_PPP_MADOCA_QZSS_L5: prefer QZSS L1/L5 while retaining L2 as the
    // additional MADOCALIB frequency in coherent MADOCA. Default true for
    // three-frequency row parity; set exactly to "0" to opt out.
    bool madoca_qzss_l5 = true;
    // GNSS_PPP_MADOCA_GLONASS: include GLONASS in coherent MADOCA unless set
    // exactly to "0". Default true.
    bool madoca_glonass = true;
    // GNSS_PPP_MADOCA_GLONASS_PHASE: allow GLONASS phase rows in coherent
    // MADOCA. Default true for MADOCALIB parity; set exactly to "0" to opt out.
    bool madoca_glonass_phase = true;
    // GNSS_PPP_MADOCA_LOW_ELEV: admit coherent MADOCA observations down to the
    // MADOCALIB 10 degree mask unless set exactly to "0". Default true.
    bool madoca_low_elev = true;
    // GNSS_PPP_MADOCA_BIAS_IDENTITY: preserve MADOCA SSR code/phase-bias
    // signal identity instead of collapsed RTCM band ids unless set exactly
    // to "0". Exact identity is required for distinct BDS-3 B2a biases.
    bool madoca_bias_identity = true;
    // GNSS_PPP_PB_ADD: add non-MADOCA SSR phase biases instead of subtracting.
    // Default false.
    bool pb_add = false;
    // GNSS_PPP_NO_PHASE_BIAS: suppress per-frequency phase-bias application
    // when present. Default false.
    bool no_phase_bias = false;
    // GNSS_PPP_L2_RESET_FIX: reset L2 ambiguity on slip when set to a value
    // whose first char is not '0'. Default false.
    bool l2_reset_fix = false;
    // GNSS_PPP_GAL_INAV: apply Galileo I/NAV ephemeris selection when set to a
    // value whose first char is not '0'. Default false.
    bool gal_inav = false;
    // GNSS_PPP_SSR_DISCNT_SLIP: detect SSR phase-bias discontinuity slips when
    // present. Default false.
    bool ssr_discnt_slip = false;
    // GNSS_PPP_NO_SOLID_TIDE: skip solid-earth tides when present.
    // Default false.
    bool no_solid_tide = false;
    // GNSS_PPP_PF_CODE_VAR_SCALE: diagnostic per-frequency code variance
    // scale applied after the RTKLIB error-ratio model. Default 1.0.
    double pf_code_var_scale = 1.0;
    // GNSS_PPP_PF_RX_ANTENNA: enable per-frequency receiver antenna correction
    // when present. Default false.
    bool pf_rx_antenna = false;
    // GNSS_PPP_PF_WET_TROP: enable per-frequency wet trop split when present.
    // Default false.
    bool pf_wet_trop = false;

    // GNSS_PPP_RES_DUMP: PPP residual diagnostic dump. Default false.
    bool res_dump = false;
    // GNSS_PPP_SATPOS_DUMP: satellite position diagnostic dump. Default false.
    bool satpos_dump = false;
    // GNSS_PPP_PFDUMP: per-frequency AR diagnostic dump. Default false.
    bool pfdump = false;
    // GNSS_PPP_PB_APPLY_DUMP: phase-bias application diagnostic dump.
    // Default false.
    bool pb_apply_dump = false;
    // GNSS_PPP_MADOCA_CBIAS_DUMP: MADOCA code/phase-bias diagnostic dump.
    // Default false.
    bool madoca_cbias_dump = false;
    // GNSS_PPP_AR_DDDUMP: double-difference AR diagnostic dump. Default false.
    bool ar_dddump = false;
    // GNSS_PPP_CLAS_NL_DEBUG: path for CLAS DD-WLNL narrow-lane component
    // diagnostic CSV. Empty disables it.
    std::string clas_nl_debug_path;
    // GNSS_PPP_CLAS_FIX_DEBUG: path for CLAS DD-WLNL fixed-position WLS
    // diagnostic CSV. Empty disables it.
    std::string clas_fix_debug_path;
    // GNSS_PPP_CLAS_FIX_REQUIRE_OSR: require a current CLAS OSR correction for
    // every DD-WLNL fixed-position observation when set exactly to "1".
    // Default false while measured.
    bool clas_fix_require_osr = false;
    // GNSS_PPP_CLAS_VERTICAL_FIX: make CLAS DD-WLNL NL prediction consistent
    // with full-CPC-corrected phase before fixed-position WLS. Default true;
    // set exactly "0" for bit-exact opt-out.
    bool clas_vertical_fix = true;
    // GNSS_PPP_CLAS_BRIDGE_CONVENTION: enable the coherent CLAS bridge
    // convention set unless set exactly to "0". Default true; the opt-out
    // restores current develop behavior for comparison.
    bool clas_bridge_convention = true;
    // GNSS_PPP_CLAS_NL_DATUM_FIX: CLAS DD-WLNL NL datum preview.
    // Under GNSS_PPP_CLAS_BRIDGE_CONVENTION default, datum reset is enabled
    // without CPC unification. With GNSS_PPP_CLAS_BRIDGE_CONVENTION=0, the
    // default restores the current develop datum reset + CPC unification
    // behavior. Values "datum" or "cpc" enable one component for diagnostics;
    // "0", "false", or "off" disable both.
    bool clas_nl_datum_reset = true;
    bool clas_nl_cpc_unified = true;
    // GNSS_PPP_CLAS_FIXED_STATE_OUTPUT: keep the accepted CLAS filter-state
    // position instead of replacing it with the standalone DD-WLNL fixed-WLS
    // position. Default true; set exactly "0" for bit-exact opt-out.
    bool clas_fixed_state_output = true;
    // GNSS_PPP_CLAS_RESAMB: publish the CLAS DD-WLNL fixed output from a
    // CLASLIB-style filter-state DD ambiguity conditioning copy when set
    // exactly to "1". Default false while measured.
    bool clas_resamb = false;
    // GNSS_PPP_CLAS_DD_FILTER: enable the experimental CLAS DD PPP-RTK filter
    // scaffold when set exactly to "1". Default false; exact "0" and unset are
    // no-ops for bit-exact legacy CLAS/MADOCA output.
    bool clas_dd_filter = false;
    // GNSS_PPP_CLAS_DD_DIAG: path for CLAS DD-filter diagnostic CSV output.
    // Empty disables it.
    std::string clas_dd_diag_path;
    // GNSS_PPP_CLAS_DD_STATE_DUMP: path for versioned CLAS DD-filter state
    // rows (position and adaptive ionosphere). Empty disables it.
    std::string clas_dd_state_dump_path;
    // GNSS_PPP_CLAS_DD_ROW_DUMP: path for versioned CLAS DD measurement rows.
    // Empty disables it.
    std::string clas_dd_row_dump_path;
    // GNSS_PPP_CLAS_MRTKLIB_FLOAT_PARITY: use the MRTKLIB-equivalent CLAS
    // float variance model unless set exactly to "0". Default true.
    bool clas_mrtklib_float_parity = true;
    // GNSS_PPP_CLAS_AR_HELD_MIN_DD_ROWS: held-continuation floor used only while a
    // prior direct state-DD hold remains active and slip-valid. A candidate
    // below MRTKLIB minamb=6 is publication-only: it cannot replace/apply
    // hold constraints and advances the internal FLOAT lifecycle. Values
    // 2..6 are accepted; invalid and unset values retain the validated
    // four-row held continuation default. Set 6 explicitly as a kill switch.
    int clas_ar_held_minimum_dd_rows = 4;
    // GNSS_PPP_CLAS_AR_HELD_MAX_PUBLICATION_STREAK: maximum number of
    // consecutive publication-only reduced-row FIX epochs authorized by the
    // same still-valid full-row hold. Values 1..5 are accepted; invalid and
    // unset values retain the validated five-epoch bound. Set 1 explicitly
    // to recover the one-epoch bridge behavior.
    int clas_ar_held_maximum_publication_streak = 5;
    // GNSS_PPP_CLAS_OUTAGE_RESET_PARITY: clear a satellite's per-frequency
    // outage counter (ambiguity.outage_count) as soon as this epoch's raw
    // observation for that frequency is usable, mirroring MRTKLIB's
    // udbias_ppp()/vsat-gated outc[f]=0 clear (mrtk_ppp_rtk.c ~2342) that
    // our port was missing at the point per_sat_outage is evaluated. Without
    // it, a single missed post-fit acceptance leaves the counter parked
    // above maxout forever (reset_frequency() preserves, never zeroes, an
    // overflowed count -- matching MRTKLIB's own increment-before-test
    // ordering) and "outage_sat" re-fires every subsequent epoch even while
    // the satellite is observed and corrected continuously. Default true
    // (fix ON); exact "0" restores the unconditional-increment-only legacy
    // behavior byte-for-byte.
    bool clas_outage_reset_parity = true;
    // GNSS_PPP_CLAS_TIDE_NO_PERMANENT: omit the legacy permanent-deformation
    // elimination term (0.1196*(1.5*sin^2(phi)-0.5) up, 0.0247*sin(2*phi)
    // north) from the CLAS receiver solid-earth tide when set exactly to "1".
    // MRTKLIB v0.4.2 and v0.5.1 call tidedisp(opt=5) from clas_osr_zdres()
    // (mrtk_clas_osr.c: solid(1)+pole(4)); the permanent term needs opt bit 8
    // (mrtk_tides.c:128) and is therefore NOT applied by the pinned reference.
    // Default false keeps the historical term for bit-exact legacy output.
    bool clas_tide_no_permanent = false;
    // GNSS_PPP_CLAS_RECEIVER_TIDE: feed the CLAS receiver tide displacement
    // (solid + pole [+ grid ocean loading for the hard-coded network 7]) into
    // the OSR measurement geometry, exactly as MRTKLIB clas_osr_zdres() does
    // with "rr[i] += disp[i]" before the geometric distance
    // (mrtk_clas_osr.c:1055-1100), while the filter position state stays
    // tide-free. The displacement was already computed per epoch
    // (CLASEpochContext::receiver_tide_displacement) but only the CLAS DD
    // scaffold consumed it, so the default OSR filter modelled a site with no
    // tide at all. Exact "1" enables; default false is bit-identical legacy.
    // For networks other than 7 (no ocean-loading table available) only the
    // solid and pole terms are applied.
    bool clas_receiver_tide = false;
    // GNSS_PPP_CLAS_GRID_BLQ: path to the official CLAS ocean-loading table
    // (clas_grid.blq, records "<network>-<grid>"). When set together with
    // GNSS_PPP_CLAS_RECEIVER_TIDE=1 the grid ocean loading is interpolated for
    // every network exactly as MRTKLIB ocean_tide_clasgrid() does; unset keeps
    // the embedded network-7 table (other networks: solid + pole only).
    std::string clas_grid_blq_path;
    // GNSS_PPP_CLAS_SIS_BOUNDARY: apply the CLAS SIS continuity delta with
    // CLASLIB-style SSR-update-boundary semantics (hold the delta captured at
    // a 30s orbit/clock boundary for the following 15s, matching the
    // CLASLIB adjust_prc/adjust_cpc boundary window) when set exactly to
    // "1", replacing the (unreachable on real CLAS data) 30s phase-bias-lag
    // condition for the gated path. Default false; exact "0" and unset are
    // no-ops for bit-exact legacy CLAS output.
    bool clas_sis_boundary = false;
    // GNSS_PPP_CLAS_BASE_CLOCK_PARITY: select CLASLIB-equivalent base-bank
    // step-hold clocks (orbit-anchored, no future samples, no merged-network
    // overwrite, no linear interpolation) for CLAS OSR positioning when set
    // exactly to "1". Default false; exact "0" and unset preserve State B
    // merged-clock byte identity.
    bool clas_base_clock_parity = false;
    // GNSS_PPP_CLAS_AMB_DATUM: align CLAS OSR carrier phase ambiguity states
    // with CLASLIB by subtracting the full CPC before ambiguity estimation.
    // Default follows the residual-phase-trop surface; explicit boolean values
    // still force diagnostics.
    bool clas_amb_datum = false;
    // GNSS_PPP_CLAS_AMB_DATUM_DUMP: path for native CLAS phase-row ambiguity
    // convention diagnostics. Empty disables it.
    std::string clas_amb_datum_dump_path;
    // GNSS_PPP_CLAS_AMB_DATUM_RESIDUAL_PHASE_TROP: with AMB_DATUM full-CPC
    // phase rows, keep only the residual trop model
    // (native mapped ZTD - CLAS CPC trop) and its Jacobian. Default true after
    // the S31 all-epoch CLASLIB-oracle gate; set exactly "0" for bit-exact
    // opt-out.
    bool clas_amb_datum_residual_phase_trop = true;
    // GNSS_PPP_CLAS_TROP_PRIOR_VARIANCE /
    // GNSS_PPP_CLAS_TROP_INITIAL_VARIANCE /
    // GNSS_PPP_CLAS_TROP_PROCESS_NOISE: CLAS trop state tuning overrides.
    // The residual-phase-trop surface defaults initial variance to 1e-4.
    // Values <= 0 leave PPPConfig defaults.
    double clas_trop_prior_variance = 0.0;
    double clas_trop_initial_variance = 1e-4;
    double clas_trop_process_noise = 0.0;
    // GNSS_PPP_CLAS_TX_TIME_SIGN_FIX: preview RTKLIB/CLASLIB transmit-time
    // iteration for CLAS SSR satellite positions. Default false; set exactly
    // "1" to enable. The default and exact "0" preserve legacy bit-exact
    // behavior because the S28 rollout rule rejected this term as default-on.
    bool clas_tx_time_sign_fix = false;
    // GNSS_PPP_CLAS_RX_ANTENNA: materialize CLAS OSR receiver antenna terms
    // from the loaded ANTEX receiver entry when set exactly to "1". Default
    // false while GPS L2W ZD parity is measured.
    bool clas_rx_antenna = false;
    // GNSS_PPP_CLAS_GEOM_DUMP: path for CLAS geometry-row forensic dump.
    // Empty disables it.
    std::string clas_geom_dump_path;
    // GNSS_PPP_CLAS_GEOM_DUMP_RX_XYZ: optional forced receiver ECEF
    // "x,y,z" for GNSS_PPP_CLAS_GEOM_DUMP.
    std::string clas_geom_dump_rx_xyz;
    // GNSS_PPP_CLAS_CODE_DUMP: path for CLAS float code-row diagnostics.
    // Empty disables it.
    std::string clas_code_dump_path;
    // GNSS_PPP_CLAS_FLOAT_DUMP: path for CLAS float-position diagnostics.
    // Empty disables it.
    std::string clas_float_dump_path;
    // GNSS_PPP_CLAS_CODE_SD: form CLAS OSR code rows as same-system
    // single differences when set exactly to "1". Default false while
    // float-datum parity is measured.
    bool clas_code_sd = false;
    // GNSS_PPP_CLAS_CODE_ROW_PARITY: comma/space separated preview gate for
    // CLASLIB-style float code rows. Tokens: full-prc, sd, bias, qzss, or
    // all/claslib. Default empty preserves legacy behavior.
    bool clas_code_row_full_prc = false;
    bool clas_code_row_sd = false;
    bool clas_code_row_bias_identity = false;
    bool clas_code_row_qzss = false;
    // GNSS_PPP_CLAS_ATMOS_GRID_MATRIX: use the CLASLIB grid-point selection
    // and matrix interpolation path for expanded CLAS atmosphere rows when
    // set exactly to "1". Default false while issue #8 parity is measured.
    bool clas_atmos_grid_matrix = false;
    // GNSS_PPP_CLAS_ATMOS_LIFECYCLE: consume regenerated CLAS atmosphere
    // lifecycle grid-bank tokens and pair them with CLASLIB matrix grid
    // selection when set exactly to "1". Default false while issue #8 parity
    // is measured; exact "0" preserves legacy CSV artifact semantics.
    bool clas_atmos_lifecycle = false;
    // GNSS_PPP_CLAS_TROP_CLIMATOLOGY: replace the legacy fixed CLAS zenith
    // hydro/wet trop constants with the in-tree seasonal climatology when set
    // exactly to "1". Default false while A4b GPS L2W trop parity is measured.
    bool clas_trop_climatology = false;
    // GNSS_PPP_CLAS_TROP_GRID_PARITY: evaluate CLAS OSR trop_correction_m with
    // CLASLIB grid ztd/zwd composition (get_stTv + NMF mapping) when set
    // exactly to "1". Default false so gate-off GPS/QZSS outputs stay
    // byte-identical.
    bool clas_trop_grid_parity = false;
    // GNSS_PPP_CLAS_STEC_CONSTRAINT: preview CLASLIB-style STEC constraints
    // on estimated CLAS ionosphere states when set exactly to "1". Default
    // false while issue #8 filter-side parity is measured.
    bool clas_stec_constraint = false;
    // GNSS_PPP_CLAS_QZSS_S_PRN_FIX: map compact CLAS legacy S120..S122
    // correction labels to QZSS J01..J03 when set exactly to "1".
    // Default false while QZSS residual parity is measured.
    bool clas_qzss_s_prn_fix = false;
    // GNSS_PPP_CLAS_PHASE_ROW_DUMP: append phase ZD rows to the
    // GNSS_PPP_CLAS_CODE_DUMP CSV when set exactly to "1". Default false so
    // legacy code-only dumps (A4b anchor) stay byte-identical.
    bool clas_phase_row_dump = false;
    // GNSS_PPP_CLAS_POST_RESET_RATIO_FLOOR: measurement-only override that
    // rejects an otherwise-accepted CLAS kinematic direct-state-DD AR
    // candidate (tryDirectStateDdFix in ppp_ar.cpp) when it occurs within
    // 1.0 s of the most recent CLAS kinematic full-state reset (FLOATCNT
    // wipe or MAXDIFFP/HOLDCONT-DBG-RESET teardown, tracked by
    // clas_last_full_state_reset_time_ in ppp_clas_epoch.cpp), a maxdiff-only
    // seed rejection has occurred since that reset, and the candidate ratio
    // is below this floor. The accepted AR/hold remains internal, but its
    // hold series is quarantined from FIX publication until the next
    // full-state reset; these administrative FLOAT outputs do not advance
    // FLOATCNT. Default 0.0 disables the feature (bit-identical); any value
    // > 0 activates it. Default 5.0 (validated across 6 PPC runs).
    double clas_post_reset_ratio_floor = 5.0;
    // GNSS_PPP_CLAS_POST_RESET_QUARANTINE_MAX_NFIX: when > 0 and
    // GNSS_PPP_CLAS_POST_RESET_RATIO_FLOOR is active, restricts the
    // quarantine trigger to seeds whose fixed-ambiguity count (nfix) is at
    // most this value. Seeds with nfix above the limit pass through the
    // quarantine gate unconditionally. Default 7 (separates the nagoya_run2
    // cold-start burst at nfix=7 from good mature-hold clusters at nfix>=13,
    // validated across 6 PPC runs with zero new >3m errors).
    int clas_post_reset_quarantine_max_nfix = 7;
    // GNSS_PPP_CLAS_GALILEO: when exactly "1", the kinematic CLAS parity
    // path forms Galileo E1/E5a rows. CLAS broadcasts Galileo biases for
    // L1X/L5X while receivers report C1C/C5Q, so the biases come from the
    // same-band signal (MRTKLIB v0.6.5+). The profile also re-initializes
    // a full reset from the pre-FDE seed and drops DD code rows above 20 m
    // while the position is still seed-quality. Default false (the
    // MRTKLIB v0.5.1 GPS+QZSS filter, bit-identical).
    bool clas_galileo = false;
    // GNSS_PPP_CLAS_MAXDIFFP_POSITION_ONLY: when exactly "1", the kinematic
    // CLAS maxdiffp watchdog (filter more than 10 m from SPP for more than
    // five epochs) moves only the position states to the SPP seed, as
    // MRTKLIB's ppp_rtk_pos() does. Velocity, acceleration, ambiguity and
    // ionosphere states are kept. Default false: the parity path tears the
    // whole filter down (bit-identical).
    bool clas_maxdiffp_position_only = false;
    // GNSS_PPP_CLAS_RESET_KEEP_VELOCITY: when exactly "1", a full kinematic
    // CLAS filter reset (FLOATCNT, maxdiffp, too few satellites) keeps the
    // velocity states and their covariance and restores them when the filter
    // is re-initialized from the SPP seed, if that happens within 2 s.
    // Ambiguity and ionosphere states are still cleared. Default false
    // (velocity restarts at zero, bit-identical).
    bool clas_reset_keep_velocity = false;
    // GNSS_PPP_CLAS_MAXDIFFP_CODE_CONSISTENCY_M: when positive, the kinematic
    // CLAS maxdiffp watchdog skips its reset on an epoch whose prefit L1 DD
    // code residuals at the predicted filter position have a median absolute
    // value below this many metres: the float agrees with the code rows, so
    // the SPP seed is the outlier (NLOS in an urban canyon). The divergence
    // count is kept, so the next epoch is tested again. Default 0 (off,
    // bit-identical).
    double clas_maxdiffp_code_consistency_m = 0.0;
    // GNSS_PPP_CLAS_UNTRUSTED_SEED_AR_CODE_M: when positive, a kinematic
    // CLAS epoch whose SPP seed is untrusted (failed, chi-square rejected or
    // more than 10 m from the float) still attempts AR if this epoch's
    // prefit L1 code residual median at the predicted float is below this
    // many metres. Default 0 (AR suppressed on every such epoch,
    // bit-identical).
    double clas_untrusted_seed_ar_code_m = 0.0;
    // GNSS_PPP_CLAS_FIX_START_CODE_M: when positive, a kinematic CLAS fix
    // that would start a FIX segment (the previous epoch published no FIX)
    // is published as FLOAT when this epoch's prefit L1 code residual median
    // at the predicted float exceeds this many metres: the float has
    // converged away from the code rows. The AR result stays internal, as
    // for the post-reset quarantine. Default 0 (off, bit-identical).
    double clas_fix_start_code_m = 0.0;
    // GNSS_PPP_CLAS_RECOVERY_CODE_M: when positive, a kinematic CLAS fix
    // inside the 30-epoch seed-AR recovery window (after a maxdiff sample or
    // failed SPP seed) skips the recovery floor (nb >= 7 and the elevated
    // ratio) if this epoch's prefit L1 code residual median at the predicted
    // float is below this many metres. Default 0 (off, bit-identical).
    double clas_recovery_code_m = 0.0;
    // GNSS_PPP_CLAS_FIRST_FIX_AR_ALPHA: MRTKLIB F-test significance level in
    // percent (0.1, 0.5, 1, 5, 10 or 20) for a kinematic CLAS fix that would
    // start a FIX segment, i.e. the previous epoch published no FIX. Fixes
    // that continue a segment keep the clas.toml 10%. 0 (unset, or a level
    // outside the table) leaves every fix at 10% (bit-identical).
    double clas_first_fix_ar_alpha_pct = 0.0;
    // GNSS_PPP_CLAS_SEED_RESIDUAL_EXCLUSION_M: pseudorange large-residual
    // exclusion threshold of the CLAS kinematic SPP seed (claslib exclsat(),
    // MRTKLIB v0.7.4 CLAS seed default 20 m, more than 7 rows). <= 0 restores
    // the earlier seed without the exclusion.
    double clas_seed_residual_exclusion_m = 20.0;
    // GNSS_PPP_CLAS_HOLD_CONT_MIN_TRACK: measurement-only override for the
    // CLAS kinematic maxdiff-only hold-continuation carve-out's minimum
    // track-record age gate (kClasHoldContinuationMinTrackRecordFixes at its
    // definition in ppp_clas_epoch.cpp). Default -1 (unset) preserves the
    // built-in default of 60, bit-identical; any value >= 0 overrides it.
    int clas_hold_cont_min_track = -1;
    // GNSS_PPP_CLAS_PAR_FREQ_GATE: when exactly "1", the CLAS kinematic
    // direct state-DD partial-AR exclusion loop only tries satellites that
    // pass MRTKLIB's resamb gate (mrtk_ppp_rtk.c elsort loop: a satellite is
    // skipped when more than one of the nf configured frequencies is not both
    // observed (vsat) and locked (lock > 0)).  clas.toml uses l1+2+3 (nf = 3)
    // and this implementation tracks L1/L2 states only, so the gate means
    // "at least two active locked frequency states".  Default false keeps the
    // historical one-state minimum (bit-identical).
    bool clas_par_freq_gate = false;
    // GNSS_PPP_DEBUG: general PPP debug logging. Default false.
    bool debug = false;

    static PPPEnvOverrides fromEnvironment();
};

const PPPEnvOverrides& pppEnvOverrides();

}  // namespace libgnss
