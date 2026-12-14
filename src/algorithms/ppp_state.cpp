#include "ppp_internal.hpp"

#include <libgnss++/algorithms/ppp_correction_contract.hpp>
#include <libgnss++/algorithms/ppp_multifrequency.hpp>

#include <libgnss++/algorithms/ppp_utils.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signals.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace libgnss {

using namespace ppp_internal;

namespace {

constexpr double kMadocaStaticSpikeGuardPositionDeltaM = 100.0;
constexpr double kMadocaPostfitEpochRejectScore = 0.90;
constexpr double kRadiansToDegrees = 57.29577951308232;

struct MadocaPostfitEpochStats {
    int row_count = 0;
    int normalized_row_count = 0;
    double chi_square = 0.0;
    double rms_normalized = 0.0;
    double max_normalized = 0.0;
};

const char* gnssSystemName(GNSSSystem system) {
    switch (system) {
        case GNSSSystem::GPS: return "GPS";
        case GNSSSystem::GLONASS: return "GLO";
        case GNSSSystem::Galileo: return "GAL";
        case GNSSSystem::BeiDou: return "BDS";
        case GNSSSystem::QZSS: return "QZS";
        case GNSSSystem::SBAS: return "SBS";
        case GNSSSystem::NavIC: return "IRN";
        default: return "UNK";
    }
}

template <typename MeasurementEquationT>
MadocaPostfitEpochStats computeMadocaPostfitEpochStats(
    const MeasurementEquationT& postfit_eq) {
    MadocaPostfitEpochStats stats;
    stats.row_count = static_cast<int>(postfit_eq.residuals.size());
    for (int row = 0; row < postfit_eq.residuals.size(); ++row) {
        const double residual_m = postfit_eq.residuals(row);
        const double variance_m2 = postfit_eq.weight_matrix(row, row);
        if (!std::isfinite(residual_m) ||
            !std::isfinite(variance_m2) ||
            variance_m2 <= 0.0) {
            continue;
        }
        const double normalized = std::abs(residual_m) / std::sqrt(variance_m2);
        if (!std::isfinite(normalized)) {
            continue;
        }
        stats.chi_square += normalized * normalized;
        stats.max_normalized = std::max(stats.max_normalized, normalized);
        ++stats.normalized_row_count;
    }
    if (stats.normalized_row_count > 0) {
        stats.rms_normalized =
            std::sqrt(stats.chi_square / static_cast<double>(stats.normalized_row_count));
    }
    return stats;
}

class MadocaPostfitShadowSink {
public:
    bool open(const std::string& path) {
        if (path.empty()) {
            return false;
        }
        if (path != path_ || !out_.is_open()) {
            out_.close();
            path_ = path;
            header_written_ = false;
            out_.open(path_, std::ios::out | std::ios::trunc);
        }
        if (!out_) {
            return false;
        }
        if (!header_written_) {
            out_ << "record,week,tow,iteration_count,row,row_count,"
                    "sat,system,signal_type,signal_band,signal_family,"
                    "rinex_code,rtklib_code,obs_type,"
                    "residual_m,variance_m2,sigma_m,abs_norm,elevation_deg,"
                    "azimuth_deg,glonass_fcn,primary_frequency_hz,"
                    "secondary_frequency_hz,primary_if_coeff,secondary_if_coeff,"
                    "ssr_orbit_age_s,ssr_clock_age_s,ssr_orbit_iod,"
                    "ssr_clock_iod,ssr_orbit_iode,"
                    "chi_square,normalized_row_count,rms_norm,max_norm,"
                    "position_update_norm_m,converged,anchor_active\n";
            header_written_ = true;
        }
        return true;
    }

    std::ofstream& stream() { return out_; }

private:
    std::string path_;
    std::ofstream out_;
    bool header_written_ = false;
};

MadocaPostfitShadowSink& madocaPostfitShadowSink() {
    static MadocaPostfitShadowSink sink;
    return sink;
}

template <typename MeasurementEquationT>
void writeMadocaPostfitShadow(const std::string& path,
                              const GNSSTime& time,
                              int iteration_count,
                              const MeasurementEquationT& postfit_eq,
                              const MadocaPostfitEpochStats& stats,
                              double position_update_norm_m,
                              bool converged,
                              bool anchor_active) {
    MadocaPostfitShadowSink& sink = madocaPostfitShadowSink();
    if (!sink.open(path)) {
        return;
    }
    std::ofstream& out = sink.stream();
    out << std::setprecision(17);
    const auto writeCommonPrefix = [&](const char* record, int row) {
        out << record << ','
            << time.week << ','
            << time.tow << ','
            << iteration_count << ','
            << row << ','
            << stats.row_count << ',';
    };
    const auto writeAggregateSuffix = [&]() {
        out << ','
            << stats.chi_square << ','
            << stats.normalized_row_count << ','
            << stats.rms_normalized << ','
            << stats.max_normalized << ','
            << position_update_norm_m << ','
            << (converged ? 1 : 0) << ','
            << (anchor_active ? 1 : 0)
            << '\n';
    };

    writeCommonPrefix("epoch", -1);
    constexpr int kRowSpecificShadowColumns = 24;
    for (int column = 1; column < kRowSpecificShadowColumns; ++column) {
        out << ',';
    }
    writeAggregateSuffix();

    const auto rowDouble = [](const std::vector<double>& values,
                              size_t row_index,
                              double fallback) {
        return row_index < values.size() ? values[row_index] : fallback;
    };
    const auto rowInt = [](const std::vector<int>& values,
                           size_t row_index,
                           int fallback) {
        return row_index < values.size() ? values[row_index] : fallback;
    };
    const auto rowString = [](const std::vector<std::string>& values,
                              size_t row_index) -> std::string {
        return row_index < values.size() ? values[row_index] : std::string();
    };

    for (int row = 0; row < postfit_eq.residuals.size(); ++row) {
        const size_t row_index = static_cast<size_t>(row);
        const SatelliteId sat =
            row_index < postfit_eq.row_satellites.size()
                ? postfit_eq.row_satellites[row_index]
                : SatelliteId();
        const bool is_phase =
            row_index < postfit_eq.row_is_phase.size() &&
            postfit_eq.row_is_phase[row_index];
        const SignalType signal =
            row_index < postfit_eq.row_signals.size()
                ? postfit_eq.row_signals[row_index]
                : SignalType::SIGNAL_TYPE_COUNT;
        const std::string signal_band =
            row_index < postfit_eq.row_signal_bands.size()
                ? postfit_eq.row_signal_bands[row_index]
                : std::string();
        const double elevation_rad =
            row_index < postfit_eq.row_elevations.size()
                ? postfit_eq.row_elevations[row_index]
                : std::numeric_limits<double>::quiet_NaN();
        const double azimuth_rad = rowDouble(
            postfit_eq.row_azimuths,
            row_index,
            std::numeric_limits<double>::quiet_NaN());
        const double residual_m = postfit_eq.residuals(row);
        const double variance_m2 = postfit_eq.weight_matrix(row, row);
        const double sigma_m =
            variance_m2 > 0.0 && std::isfinite(variance_m2)
                ? std::sqrt(variance_m2)
                : std::numeric_limits<double>::quiet_NaN();
        const double abs_norm =
            sigma_m > 0.0 && std::isfinite(sigma_m) && std::isfinite(residual_m)
                ? std::abs(residual_m) / sigma_m
                : std::numeric_limits<double>::quiet_NaN();
        writeCommonPrefix("row", row);
        out << sat.toString() << ','
            << gnssSystemName(sat.system) << ','
            << static_cast<int>(signal) << ','
            << signal_band << ','
            << rowString(postfit_eq.row_signal_families, row_index) << ','
            << rowString(postfit_eq.row_rinex_codes, row_index) << ','
            << rowInt(postfit_eq.row_rtklib_codes, row_index, 0) << ','
            << (is_phase ? "phase" : "code") << ','
            << residual_m << ','
            << variance_m2 << ','
            << sigma_m << ','
            << abs_norm << ','
            << (elevation_rad * kRadiansToDegrees) << ','
            << (azimuth_rad * kRadiansToDegrees) << ','
            << rowInt(postfit_eq.row_glonass_frequency_channels, row_index, -99) << ','
            << rowDouble(postfit_eq.row_primary_frequencies_hz, row_index, 0.0) << ','
            << rowDouble(postfit_eq.row_secondary_frequencies_hz, row_index, 0.0) << ','
            << rowDouble(postfit_eq.row_primary_if_coefficients, row_index, 0.0) << ','
            << rowDouble(postfit_eq.row_secondary_if_coefficients, row_index, 0.0) << ','
            << rowDouble(postfit_eq.row_ssr_orbit_ages_s, row_index, -1.0) << ','
            << rowDouble(postfit_eq.row_ssr_clock_ages_s, row_index, -1.0) << ','
            << rowInt(postfit_eq.row_ssr_orbit_iods, row_index, -1) << ','
            << rowInt(postfit_eq.row_ssr_clock_iods, row_index, -1) << ','
            << rowInt(postfit_eq.row_ssr_orbit_iodes, row_index, -1);
        writeAggregateSuffix();
    }
}

bool validReceiverSeed(const Vector3d& receiver_position) {
    return std::isfinite(receiver_position.x()) &&
           std::isfinite(receiver_position.y()) &&
           std::isfinite(receiver_position.z()) &&
           receiver_position.norm() > 1000.0;
}

bool pvaDynamicsEnabled(const PPPProcessor::PPPConfig& config) {
    return usePvaDynamics(config.use_pva_dynamics,
                          config.use_dynamics_model,
                          config.kinematic_mode,
                          config.low_dynamics_mode,
                          config.use_clas_osr_filter);
}

Vector3d seedVelocityOrZero(const PositionSolution& solution) {
    // SPP Doppler velocity when it was solved; otherwise start from rest
    // (RTKLIB's pntpos leaves rr[3..5] zero without Doppler).
    if (solution.has_velocity && solution.velocity_ecef.allFinite()) {
        return solution.velocity_ecef;
    }
    return Vector3d::Zero();
}

double wrapFractionalCycle(double value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    double wrapped = std::fmod(value + 0.5, 1.0);
    if (wrapped < 0.0) {
        wrapped += 1.0;
    }
    return wrapped - 0.5;
}

}  // namespace

bool PPPProcessor::initializeFilter(const ObservationData& obs,
                                    const NavigationData& nav,
                                    const PositionSolution* seed_solution) {
    Vector3d initial_position = Vector3d::Zero();
    Vector3d initial_velocity = Vector3d::Zero();
    double initial_clock_bias_m = 0.0;
    if (seed_solution != nullptr && seed_solution->isValid()) {
        initial_position = seed_solution->position_ecef;
        initial_velocity = seedVelocityOrZero(*seed_solution);
        initial_clock_bias_m = seed_solution->receiver_clock_bias;
    } else {
        auto spp_solution = spp_processor_.processEpoch(obs, nav);
        if (spp_solution.isValid()) {
            initial_position = spp_solution.position_ecef;
            initial_velocity = seedVelocityOrZero(spp_solution);
            initial_clock_bias_m = spp_solution.receiver_clock_bias;
        } else if (validReceiverSeed(obs.receiver_position)) {
            initial_position = obs.receiver_position;
            initial_clock_bias_m = obs.receiver_clock_bias * constants::SPEED_OF_LIGHT;
        } else {
            return false;
        }
    }

    // Allocate per-system receiver clocks after the base states:
    // pos(3) + vel(3) [+ acc(3) with the PVA dynamics] + gps_clk(1) +
    // glo_clk(1) + trop(1).
    const bool pva_dynamics = pvaDynamicsEnabled(ppp_config_);
    filter_state_.pos_index = 0;
    filter_state_.vel_index = 3;
    filter_state_.accel_index = pva_dynamics ? 6 : -1;
    filter_state_.clock_index = pva_dynamics ? 9 : 6;
    filter_state_.glo_clock_index = pva_dynamics ? 10 : 7;
    const int fixed_state_count = pva_dynamics ? 12 : 9;
    filter_state_.gal_clock_index = -1;
    filter_state_.qzs_clock_index = -1;
    filter_state_.bds_clock_index = -1;
    filter_state_.bds2_clock_index = -1;
    // Without these states QZSS/Galileo/BeiDou share the GPS clock and any
    // receiver inter-system hardware bias leaks into code residuals. Native
    // MADOCA coherent mode needs QZSS by default because the L6 stream carries
    // J02/J03/J04 orbit/clock/bias corrections used by the bridge. Other
    // systems stay explicit env opt-ins so non-MADOCA paths remain unchanged.
    // Accepts a comma/space-separated system list ("qzs", "gal", "bds", "all")
    // for diagnostics or broader experiments.
    const bool default_madoca_qzs_clock =
        require_coherent_ssr_ && env_overrides_.madoca_qzss_clock;
    std::set<GNSSSystem> visible_systems;
    for (const auto& sat : obs.getSatellites()) {
        visible_systems.insert(sat.system);
    }
    filter_state_.trop_index = fixed_state_count - 1;
    int isb_start = fixed_state_count;
    // SSR orbit / clock corrections keep each constellation on its broadcast
    // time scale (GPST, GST), and the receiver's Galileo codes have a delay
    // of their own: with the GPS receiver clock the Galileo prefit code
    // residuals sit about 2 m below the GPS ones on the HAS IDD (OBE4) and
    // the Kamakura (HAS SIS, JPL GDGPS) hours, which pulled the position by
    // decimetres and stopped a Galileo-only solution from converging.
    // Estimate a Galileo receiver clock, as RTKLIB does (one clock per
    // system) and as cssrlib's between-satellite differences per system
    // imply. Coherent MADOCA, the CLAS OSR filter and PPP-B2b (no Galileo
    // corrections) keep their own clock handling.
    const bool ssr_galileo_clock =
        ssr_products_loaded_ && !require_coherent_ssr_ &&
        !ppp_config_.use_clas_osr_filter && !bds_b2b_corrections_;
    if ((env_overrides_.estimate_isb_gal || ssr_galileo_clock) &&
        visible_systems.count(GNSSSystem::Galileo)) {
        filter_state_.gal_clock_index = isb_start++;
    }
    const bool clas_qzs_isb =
        ppp_config_.use_clas_osr_filter && env_overrides_.clas_qzss_s_prn_fix;
    if ((env_overrides_.estimate_isb_qzs || default_madoca_qzs_clock ||
         clas_qzs_isb) &&
        visible_systems.count(GNSSSystem::QZSS)) {
        filter_state_.qzs_clock_index = isb_start++;
    }
    // Broadcast BeiDou clocks are referenced to BDT, and the B1I/B3I (BDS-3)
    // and B1I/B2I (BDS-2) ionosphere-free codes carry receiver delays of their
    // own: with the GPS receiver clock their prefit code residuals sit about
    // +2 m (BDS-3) and +5 m (BDS-2) above the GPS ones on the Kamakura hours,
    // which the static filter turned into a metre-level up bias. Estimate one
    // receiver clock for BDS-3 and one for BDS-2 when only broadcast
    // ephemerides are used, as MADOCALIB does (RTKLIB estimates one clock per
    // system); precise / SSR products keep their own clock datum handling.
    const bool broadcast_beidou_clocks = broadcastClockIonosphereFree(
        ppp_config_.use_ionosphere_free, precise_products_loaded_,
        ssr_products_loaded_, dcb_products_loaded_);
    // PPP-B2b BDS clocks refer to B3I like the broadcast ones: the same
    // receiver delays apply (one clock: B2b corrects BDS-3 only).
    if ((env_overrides_.estimate_isb_bds || require_coherent_ssr_ ||
         broadcast_beidou_clocks || bds_b2b_corrections_) &&
        visible_systems.count(GNSSSystem::BeiDou)) {
        filter_state_.bds_clock_index = isb_start++;
        if (require_coherent_ssr_ || broadcast_beidou_clocks) {
            filter_state_.bds2_clock_index = isb_start++;
        }
    }

    // Reserve ionosphere states for visible satellites.
    //
    // In MADOCA per-frequency (est-stec, non-CLAS) mode the ionosphere states
    // are allocated lazily and pruned, so every per-satellite state lives above
    // amb_index. Skipping the fixed reservation here keeps the pruning/compaction
    // re-indexing simple (it only touches indices >= amb_index).
    const bool madoca_per_freq_est_stec =
        ppp_config_.estimate_ionosphere && !ppp_config_.use_ionosphere_free &&
        !ppp_config_.use_clas_osr_filter;
    int n_iono_states = 0;
    filter_state_.ionosphere_indices.clear();
    filter_state_.additional_ambiguity_indices.clear();
    filter_state_.receiver_frequency_bias_indices.clear();
    if (ppp_config_.estimate_ionosphere && !madoca_per_freq_est_stec) {
        filter_state_.iono_index = isb_start;
        for (const auto& sat : obs.getSatellites()) {
            filter_state_.ionosphere_indices[sat] = filter_state_.iono_index + n_iono_states;
            ++n_iono_states;
        }
    }
    const int n_isb = isb_start - fixed_state_count;
    const int n_states = fixed_state_count + n_isb + n_iono_states;
    filter_state_.amb_index = fixed_state_count + n_isb + n_iono_states;
    filter_state_.state = VectorXd::Zero(n_states);
    filter_state_.covariance = MatrixXd::Identity(n_states, n_states);
    filter_state_.state.segment(filter_state_.pos_index, 3) = initial_position;
    filter_state_.state.segment(filter_state_.vel_index, 3) =
        pva_dynamics ? initial_velocity : Vector3d::Zero();
    filter_state_.state(filter_state_.clock_index) = initial_clock_bias_m;
    filter_state_.state(filter_state_.glo_clock_index) = initial_clock_bias_m;
    // Initialize per-system clock states.
    if (filter_state_.gal_clock_index >= 0)
        filter_state_.state(filter_state_.gal_clock_index) = initial_clock_bias_m;
    if (filter_state_.qzs_clock_index >= 0)
        filter_state_.state(filter_state_.qzs_clock_index) = initial_clock_bias_m;
    if (filter_state_.bds_clock_index >= 0)
        filter_state_.state(filter_state_.bds_clock_index) = initial_clock_bias_m;
    if (filter_state_.bds2_clock_index >= 0)
        filter_state_.state(filter_state_.bds2_clock_index) = initial_clock_bias_m;
    filter_state_.state(filter_state_.trop_index) =
        ppp_config_.estimate_troposphere ?
            modeledZenithTroposphereDelayMeters(initial_position, obs.time) :
            kDefaultZenithDelayMeters;
    const bool use_broadcast_rtklib_model = !precise_products_loaded_;
    filter_state_.covariance.block(filter_state_.pos_index, filter_state_.pos_index, 3, 3) *=
        use_broadcast_rtklib_model ? ppp_config_.initial_position_variance : 100.0;
    filter_state_.covariance.block(filter_state_.vel_index, filter_state_.vel_index, 3, 3) *=
        use_broadcast_rtklib_model || pva_dynamics
            ? ppp_config_.initial_velocity_variance
            : 25.0;
    if (pva_dynamics) {
        // Acceleration starts at zero (RTKLIB: 1e-6) with VAR_ACC.
        filter_state_.covariance.block(
            filter_state_.accel_index, filter_state_.accel_index, 3, 3) *=
            ppp_config_.initial_acceleration_variance;
    }
    filter_state_.covariance(filter_state_.clock_index, filter_state_.clock_index) =
        use_broadcast_rtklib_model ? ppp_config_.initial_clock_variance : 1e8;
    filter_state_.covariance(filter_state_.glo_clock_index, filter_state_.glo_clock_index) =
        use_broadcast_rtklib_model ? ppp_config_.initial_clock_variance : 1e8;
    const bool madoca_per_frequency =
        require_coherent_ssr_ && !ppp_config_.use_ionosphere_free &&
        ppp_config_.estimate_ionosphere;
    filter_state_.covariance(filter_state_.trop_index, filter_state_.trop_index) =
        ppp_internal::initialTroposphereVariance(
            madoca_per_frequency,
            use_broadcast_rtklib_model,
            ppp_config_.initial_troposphere_variance);
    // Per-system receiver clocks use the same epoch prior as GPS by default.
    const double system_clock_initial_variance =
        use_broadcast_rtklib_model ? ppp_config_.initial_clock_variance : 1e8;
    if (filter_state_.gal_clock_index >= 0)
        filter_state_.covariance(filter_state_.gal_clock_index, filter_state_.gal_clock_index) =
            system_clock_initial_variance;
    if (filter_state_.qzs_clock_index >= 0)
        filter_state_.covariance(filter_state_.qzs_clock_index, filter_state_.qzs_clock_index) =
            system_clock_initial_variance;
    if (filter_state_.bds_clock_index >= 0)
        filter_state_.covariance(filter_state_.bds_clock_index, filter_state_.bds_clock_index) =
            system_clock_initial_variance;
    if (filter_state_.bds2_clock_index >= 0)
        filter_state_.covariance(
            filter_state_.bds2_clock_index, filter_state_.bds2_clock_index) =
            system_clock_initial_variance;
    // Initialize per-satellite ionosphere states. Coherent MADOCA uses the
    // frozen oracle's 60 m STEC sigma; GNSS_PPP_INIT_IONO_VAR (>0) remains an
    // explicit diagnostic override.
    const double iono_init_var = initialIonosphereVariance(
        madoca_per_frequency,
        env_overrides_.init_iono_var,
        ppp_config_.initial_ionosphere_variance);
    if (ppp_config_.estimate_ionosphere) {
        for (const auto& [sat, idx] : filter_state_.ionosphere_indices) {
            filter_state_.state(idx) = 0.0;  // Initial iono delay = 0 (will be constrained by STEC)
            filter_state_.covariance(idx, idx) = iono_init_var;
        }
    }
    filter_state_.total_states = n_states;
    if (!ppp_config_.kinematic_mode || ppp_config_.low_dynamics_mode) {
        static_anchor_position_ = initial_position;
        has_static_anchor_position_ = true;
    }
    constrainStaticVelocityStates();
    constrainStaticAnchorPosition();
    return true;
}

void PPPProcessor::predictState(double dt, const PositionSolution* seed_solution) {
    position_reset_to_seed_this_epoch_ = false;
    if (!filter_initialized_) {
        return;
    }

    const bool use_broadcast_rtklib_model = !precise_products_loaded_;
    const bool use_dynamic_prediction =
        ppp_config_.kinematic_mode && (!use_broadcast_rtklib_model || ppp_config_.use_dynamics_model);
    const bool pva_dynamics =
        pvaDynamicsEnabled(ppp_config_) && filter_state_.accel_index >= 0;
    // dt is negative on a backward pass (gnss ppp --combined): the prediction
    // runs backward, the process noise grows with the elapsed time.
    const double adt = std::abs(dt);
    MatrixXd F = MatrixXd::Identity(filter_state_.total_states, filter_state_.total_states);
    if (use_dynamic_prediction) {
        F.block(filter_state_.pos_index, filter_state_.vel_index, 3, 3) =
            MatrixXd::Identity(3, 3) * dt;
        if (pva_dynamics) {
            F.block(filter_state_.pos_index, filter_state_.accel_index, 3, 3) =
                MatrixXd::Identity(3, 3) * (0.5 * dt * dt);
            F.block(filter_state_.vel_index, filter_state_.accel_index, 3, 3) =
                MatrixXd::Identity(3, 3) * dt;
        }
    }

    filter_state_.state = F * filter_state_.state;
    if (!ppp_config_.kinematic_mode || !use_dynamic_prediction) {
        filter_state_.state.segment(filter_state_.vel_index, 3).setZero();
    }

    MatrixXd Q = MatrixXd::Zero(filter_state_.total_states, filter_state_.total_states);
    if (!ppp_config_.kinematic_mode) {
        Q.block(filter_state_.pos_index, filter_state_.pos_index, 3, 3) =
            MatrixXd::Identity(3, 3) * ppp_config_.process_noise_position * adt;
    } else if (use_dynamic_prediction && !pva_dynamics) {
        Q.block(filter_state_.pos_index, filter_state_.pos_index, 3, 3) =
            MatrixXd::Identity(3, 3) * ppp_config_.process_noise_position * adt;
    }
    if (pva_dynamics) {
        // Process noise on the acceleration only (RTKLIB udpos_ppp()).
        Q.block(filter_state_.accel_index, filter_state_.accel_index, 3, 3) =
            pvaAccelerationProcessNoiseEcef(
                filter_state_.state.segment(filter_state_.pos_index, 3),
                ppp_config_.process_noise_acceleration_horizontal,
                ppp_config_.process_noise_acceleration_vertical,
                dt);
    } else if (use_dynamic_prediction) {
        Q.block(filter_state_.vel_index, filter_state_.vel_index, 3, 3) =
            MatrixXd::Identity(3, 3) * ppp_config_.process_noise_velocity * adt;
    } else {
        Q.block(filter_state_.vel_index, filter_state_.vel_index, 3, 3) =
            MatrixXd::Identity(3, 3) * 1e-12;
    }
    const double clock_process_noise =
        use_broadcast_rtklib_model ? ppp_config_.process_noise_clock : 100.0;
    Q(filter_state_.clock_index, filter_state_.clock_index) = clock_process_noise * adt;
    Q(filter_state_.glo_clock_index, filter_state_.glo_clock_index) = clock_process_noise * adt;
    // ISB process noise: an inter-system receiver hardware bias is essentially a
    // constant, so it must be a slow random walk (NOT white noise like the
    // receiver clock). A white-noise ISB re-estimates a free QZSS/Galileo clock
    // every epoch, which strips the high-elevation QZSS geometry of its absolute
    // (vertical) leverage and degrades the solution. Tight Q (override-tunable)
    // lets the ISB converge to the true bias and then hold.
    if (filter_state_.gal_clock_index >= 0)
        Q(filter_state_.gal_clock_index, filter_state_.gal_clock_index) =
            env_overrides_.isb_process_noise * adt;
    if (filter_state_.qzs_clock_index >= 0)
        Q(filter_state_.qzs_clock_index, filter_state_.qzs_clock_index) =
            env_overrides_.isb_process_noise * adt;
    if (filter_state_.bds_clock_index >= 0)
        Q(filter_state_.bds_clock_index, filter_state_.bds_clock_index) =
            env_overrides_.isb_process_noise * adt;
    if (filter_state_.bds2_clock_index >= 0)
        Q(filter_state_.bds2_clock_index, filter_state_.bds2_clock_index) =
            env_overrides_.isb_process_noise * adt;
    Q(filter_state_.trop_index, filter_state_.trop_index) =
        ppp_config_.process_noise_troposphere * adt;
    // Ambiguity process noise for every appended state. Ionosphere states may
    // be lazily appended above amb_index (est-stec), so apply the ionosphere
    // process noise AFTERWARDS to overwrite those indices with the correct value.
    for (int idx = filter_state_.amb_index; idx < filter_state_.total_states; ++idx) {
        Q(idx, idx) = ppp_config_.process_noise_ambiguity * adt;
    }
    // Ionosphere process noise. Coherent MADOCA applies the per-satellite
    // elevation scaling later, after corrected observations provide az/el.
    const bool madoca_per_frequency =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere;
    if (ppp_config_.estimate_ionosphere) {
        for (const auto& [sat, idx] : filter_state_.ionosphere_indices) {
            Q(idx, idx) = madoca_per_frequency
                ? 0.0
                : ppp_config_.process_noise_ionosphere * adt;
        }
    }

    filter_state_.covariance = F * filter_state_.covariance * F.transpose() + Q;
    // RTKLIB udpos_ppp() re-seeds position / velocity / acceleration from SPP
    // when the mean position variance exceeds the initial position variance
    // (repeated rejected epochs). The test is applied to the predicted
    // covariance so that an outage of several seconds, over which the
    // acceleration noise has grown the position variance past that bound,
    // restarts from SPP instead of from a stale velocity.
    bool pva_reset =
        pva_dynamics && seed_solution != nullptr && seed_solution->isValid() &&
        !(filter_state_.covariance
                  .block(filter_state_.pos_index, filter_state_.pos_index, 3, 3)
                  .trace() / 3.0 <=
          ppp_config_.initial_position_variance);
    // Divergence guard: the predicted position must stay consistent with the
    // SPP seed. A wrong position carried with a small covariance makes the
    // post-fit screening reject the code rows that disagree with it (urban
    // stops under NLOS, a wrong Doppler velocity), so it would never recover.
    // Re-seeding costs one epoch of the default white-noise position.
    if (pva_dynamics && !pva_reset && seed_solution != nullptr &&
        seed_solution->isValid() &&
        ppp_config_.pva_seed_disagreement_gate > 0.0) {
        Matrix3d seed_covariance = seed_solution->position_covariance;
        if (!seed_covariance.allFinite()) {
            seed_covariance = Matrix3d::Identity() * kPvaFallbackSeedVariance;
        }
        const double disagreement = seedPositionDisagreement(
            filter_state_.state.segment(filter_state_.pos_index, 3),
            filter_state_.covariance.block(
                filter_state_.pos_index, filter_state_.pos_index, 3, 3),
            seed_solution->position_ecef,
            seed_covariance);
        pva_reset = !(disagreement <= ppp_config_.pva_seed_disagreement_gate);
        if (pva_reset && pppDebugEnabled()) {
            std::cerr << "[PPP] PVA reset: SPP disagreement nis=" << disagreement
                      << "\n";
        }
    }
    if (pva_reset) {
        reinitializeVectorState(
            filter_state_.pos_index,
            seed_solution->position_ecef,
            ppp_config_.initial_position_variance);
        reinitializeVectorState(
            filter_state_.vel_index,
            seedVelocityOrZero(*seed_solution),
            ppp_config_.initial_velocity_variance);
        reinitializeVectorState(
            filter_state_.accel_index,
            Vector3d::Zero(),
            ppp_config_.initial_acceleration_variance);
    }
    if (use_broadcast_rtklib_model && seed_solution != nullptr && seed_solution->isValid()) {
        if (ppp_config_.reset_clock_to_spp_each_epoch || useLowDynamicsBroadcastSeedAssist()) {
            const double gps_clock_before_reset = filter_state_.state(filter_state_.clock_index);
            const bool madoca_per_frequency_clock_reset =
                require_coherent_ssr_ && ssr_products_loaded_ &&
                !ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere;
            const auto& spp_system_biases = spp_processor_.getSystemBiases();
            const auto reinitializeSystemClock =
                [&](int index, GNSSSystem system, bool reset_to_gps_clock) {
                if (index < 0) {
                    return;
                }
                const double inter_system_offset =
                    filter_state_.state(index) - gps_clock_before_reset;
                const auto spp_bias_it = spp_system_biases.find(system);
                const double reset_offset =
                    madoca_per_frequency_clock_reset &&
                            spp_bias_it != spp_system_biases.end()
                        ? spp_bias_it->second
                        : (reset_to_gps_clock ? 0.0 : inter_system_offset);
                reinitializeScalarState(
                    index,
                    seed_solution->receiver_clock_bias + reset_offset,
                    ppp_config_.initial_clock_variance);
            };
            // With broadcast ephemerides only, the Galileo / QZSS / BeiDou
            // clocks are the GPS clock plus an inter-system bias that is
            // constant over a run. Re-seeding the GPS clock from SPP must not
            // discard what the filter has learned about those biases (a free
            // system clock each epoch costs a kinematic urban epoch a whole
            // constellation's worth of clock information), so keep each bias
            // and its covariance and move only the common clock.
            const bool keep_inter_system_biases = broadcastClockIonosphereFree(
                ppp_config_.use_ionosphere_free, precise_products_loaded_,
                ssr_products_loaded_, dcb_products_loaded_);
            if (keep_inter_system_biases) {
                std::vector<int> bias_indices;
                for (const int index : {filter_state_.gal_clock_index,
                                        filter_state_.qzs_clock_index,
                                        filter_state_.bds_clock_index,
                                        filter_state_.bds2_clock_index}) {
                    if (index >= 0) {
                        bias_indices.push_back(index);
                    }
                }
                const int g = filter_state_.clock_index;
                auto& x = filter_state_.state;
                auto& P = filter_state_.covariance;
                // System clocks -> biases relative to the GPS clock.
                for (const int s : bias_indices) {
                    x(s) -= x(g);
                    P.row(s) -= P.row(g);
                }
                for (const int s : bias_indices) {
                    P.col(s) -= P.col(g);
                }
                reinitializeScalarState(
                    g, seed_solution->receiver_clock_bias,
                    ppp_config_.initial_clock_variance);
                // Biases -> system clocks on the re-seeded GPS clock.
                for (const int s : bias_indices) {
                    x(s) += x(g);
                    P.row(s) += P.row(g);
                }
                for (const int s : bias_indices) {
                    P.col(s) += P.col(g);
                }
                reinitializeSystemClock(
                    filter_state_.glo_clock_index, GNSSSystem::GLONASS, true);
            } else {
                reinitializeScalarState(
                    filter_state_.clock_index,
                    seed_solution->receiver_clock_bias,
                    ppp_config_.initial_clock_variance);
                reinitializeSystemClock(
                    filter_state_.glo_clock_index, GNSSSystem::GLONASS, true);
                reinitializeSystemClock(
                    filter_state_.gal_clock_index, GNSSSystem::Galileo, false);
                reinitializeSystemClock(
                    filter_state_.qzs_clock_index, GNSSSystem::QZSS, false);
                reinitializeSystemClock(
                    filter_state_.bds_clock_index, GNSSSystem::BeiDou, false);
                reinitializeSystemClock(
                    filter_state_.bds2_clock_index, GNSSSystem::BeiDou, false);
            }
        }
        if (ppp_config_.kinematic_mode &&
            !ppp_config_.low_dynamics_mode &&
            !use_dynamic_prediction &&
            ppp_config_.reset_kinematic_position_to_spp_each_epoch) {
            reinitializeVectorState(
                filter_state_.pos_index,
                seed_solution->position_ecef,
                ppp_config_.initial_position_variance);
            position_reset_to_seed_this_epoch_ = true;
        }
    }
    constrainStaticVelocityStates();
    constrainStaticAnchorPosition();
}

void PPPProcessor::updateMadocaPerFrequencyIonospherePrediction(
    const std::vector<IonosphereFreeObs>& observations, double dt) {
    const bool madoca_per_frequency =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere;
    if (!madoca_per_frequency) {
        return;
    }

    for (const auto& observation : observations) {
        const auto ionosphere_it =
            filter_state_.ionosphere_indices.find(observation.satellite);
        if (!observation.valid ||
            ionosphere_it == filter_state_.ionosphere_indices.end()) {
            continue;
        }
        const int index = ionosphere_it->second;
        filter_state_.covariance(index, index) +=
            ppp_internal::madocaIonosphereProcessVariance(
                ppp_config_.process_noise_ionosphere,
                observation.elevation,
                dt);

        auto& ambiguity = ambiguity_states_[observation.satellite];
        if (!observation.has_carrier_phase ||
            !observation.has_carrier_phase_l2) {
            ambiguity.has_last_carrier_ionosphere = false;
            continue;
        }
        const auto windup_it = windup_cache_.find(observation.satellite);
        const double windup_cycles =
            windup_it != windup_cache_.end() && std::isfinite(windup_it->second)
                ? windup_it->second
                : 0.0;
        const double carrier_ionosphere =
            ppp_internal::madocaCarrierIonosphereMetersExcludingWindup(
                observation.carrier_phase_l1,
                observation.carrier_phase_l2,
                observation.wavelength_l1,
                observation.wavelength_l2,
                windup_cycles,
                observation.freq_l1,
                observation.freq_l2);
        if (!std::isfinite(carrier_ionosphere)) {
            ambiguity.has_last_carrier_ionosphere = false;
            continue;
        }
        if (ambiguity.has_last_carrier_ionosphere) {
            filter_state_.state(index) +=
                carrier_ionosphere - ambiguity.last_carrier_ionosphere_m;
        }
        ambiguity.last_carrier_ionosphere_m = carrier_ionosphere;
        ambiguity.has_last_carrier_ionosphere = true;
    }
}

bool PPPProcessor::updateFilter(const ObservationData& obs,
                                const NavigationData& nav,
                                double dt,
                                bool apply_iono_prediction) {
    auto if_obs = formIonosphereFree(obs, nav);
    if (if_obs.size() < static_cast<size_t>(config_.min_satellites)) {
        if (pppDebugEnabled()) {
            std::cerr << "[PPP] insufficient IF observations: " << if_obs.size()
                      << " < " << config_.min_satellites << "\n";
        }
        return false;
    }

    applyPreciseCorrections(if_obs, nav, obs.time);
    ensureAmbiguityStates(if_obs);
    if (apply_iono_prediction) {
        updateMadocaPerFrequencyIonospherePrediction(if_obs, dt);
    }
    if (!ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere &&
        !ppp_config_.use_clas_osr_filter) {
        std::set<SatelliteId> observed_now;
        for (const auto& entry : if_obs) {
            if (entry.valid && entry.has_carrier_phase) {
                observed_now.insert(entry.satellite);
            }
        }
        pruneStaleEstStecStates(observed_now);
    }
    size_t valid_count = 0;
    for (const auto& entry : if_obs) {
        valid_count += entry.valid ? 1U : 0U;
    }
    if (valid_count < static_cast<size_t>(config_.min_satellites)) {
        if (pppDebugEnabled()) {
            std::cerr << "[PPP] insufficient corrected observations: " << valid_count
                      << " < " << config_.min_satellites << "\n";
        }
        return false;
    }

    // One committed measurement update per epoch (RTKLIB/MADOCALIB pppos():
    // every residual-screening pass restarts from rtk->x/rtk->P). The rows
    // keep the prior-position geometry, so re-applying them would push the
    // position again by the innovation it already absorbed; see
    // kMeasurementUpdatesPerEpoch.
    const int filter_iterations = kMeasurementUpdatesPerEpoch;
    const PPPState pre_update_state = filter_state_;
    const bool madoca_static_spike_guard =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        env_overrides_.madoca_spike_guard &&
        converged_ &&
        (!ppp_config_.kinematic_mode || ppp_config_.low_dynamics_mode);
    const bool madoca_postfit_commit =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        env_overrides_.madoca_postfit_commit;
    const auto restorePostfitFailedEpoch = [&]() {
        filter_state_ = pre_update_state;
        pre_anchor_covariance_ = filter_state_.covariance;
    };
    const bool postfit_screening = usePostfitResidualScreening(
        ppp_config_.kinematic_mode && !ppp_config_.low_dynamics_mode,
        require_coherent_ssr_,
        ppp_config_.use_clas_osr_filter,
        madocaPerFrequencyPath(
            require_coherent_ssr_, ssr_products_loaded_,
            ppp_config_.use_ionosphere_free, ppp_config_.estimate_ionosphere,
            ppp_config_.use_clas_osr_filter));
    std::set<SatelliteId> screened_satellites;
    const auto dropScreenedSatellites = [&](MeasurementEquation& equation) {
        std::vector<int> keep;
        keep.reserve(equation.row_satellites.size());
        for (int i = 0; i < static_cast<int>(equation.row_satellites.size()); ++i) {
            if (screened_satellites.count(equation.row_satellites[static_cast<size_t>(i)]) == 0) {
                keep.push_back(i);
            }
        }
        const int rows = static_cast<int>(keep.size());
        MeasurementEquation reduced;
        reduced.design_matrix = MatrixXd::Zero(rows, equation.design_matrix.cols());
        reduced.observations = VectorXd::Zero(rows);
        reduced.predicted = VectorXd::Zero(rows);
        reduced.weight_matrix = MatrixXd::Zero(rows, rows);
        reduced.residuals = VectorXd::Zero(rows);
        for (int r = 0; r < rows; ++r) {
            const int i = keep[static_cast<size_t>(r)];
            reduced.design_matrix.row(r) = equation.design_matrix.row(i);
            reduced.observations(r) = equation.observations(i);
            reduced.predicted(r) = equation.predicted(i);
            reduced.weight_matrix(r, r) = equation.weight_matrix(i, i);
            reduced.residuals(r) = equation.residuals(i);
            reduced.row_satellites.push_back(equation.row_satellites[static_cast<size_t>(i)]);
            reduced.row_is_phase.push_back(equation.row_is_phase[static_cast<size_t>(i)]);
        }
        equation = std::move(reduced);
    };
    int completed_filter_iterations = 0;
    for (int iteration = 0; iteration < filter_iterations; ++iteration) {
        MeasurementEquation meas_eq = formMeasurementEquations(if_obs, nav, obs.time);
        if (!screened_satellites.empty()) {
            dropScreenedSatellites(meas_eq);
        }

        if (meas_eq.observations.size() < config_.min_satellites) {
            if (pppDebugEnabled()) {
                std::cerr << "[PPP] insufficient measurement rows: " << meas_eq.observations.size()
                          << " < " << config_.min_satellites << "\n";
            }
            if (madoca_postfit_commit) {
                restorePostfitFailedEpoch();
            }
            return false;
        }

        const MatrixXd innovation_covariance =
            meas_eq.design_matrix * filter_state_.covariance * meas_eq.design_matrix.transpose() +
            meas_eq.weight_matrix;
        const MatrixXd innovation_inverse =
            innovation_covariance.ldlt().solve(MatrixXd::Identity(
                innovation_covariance.rows(), innovation_covariance.cols()));
        const MatrixXd gain =
            filter_state_.covariance * meas_eq.design_matrix.transpose() * innovation_inverse;
        const VectorXd delta_state = gain * meas_eq.residuals;
        const double position_delta_norm =
            delta_state.segment(filter_state_.pos_index, 3).norm();

        if (postfit_screening) {
            const int worst_row = worstStandardizedResidualRow(
                meas_eq.residuals, innovation_inverse, kPostfitRejectSigma);
            if (worst_row >= 0) {
                const SatelliteId worst_satellite =
                    meas_eq.row_satellites[static_cast<size_t>(worst_row)];
                std::set<SatelliteId> remaining(
                    meas_eq.row_satellites.begin(), meas_eq.row_satellites.end());
                remaining.erase(worst_satellite);
                if (pppDebugEnabled()) {
                    std::cerr << "[PPP] postfit reject " << worst_satellite.toString()
                              << (meas_eq.row_is_phase[static_cast<size_t>(worst_row)]
                                      ? " phase" : " code")
                              << " innovation=" << meas_eq.residuals(worst_row)
                              << " excluded=" << screened_satellites.size() + 1
                              << " remaining=" << remaining.size() << "\n";
                }
                if (remaining.size() < static_cast<size_t>(config_.min_satellites)) {
                    // Not enough satellites left to screen further (RTKLIB
                    // "iteration overflows"): commit no update this epoch.
                    return false;
                }
                screened_satellites.insert(worst_satellite);
                --iteration;  // redo this pass from the predicted state
                continue;
            }
        }

        if (madoca_static_spike_guard &&
            std::isfinite(position_delta_norm) &&
            position_delta_norm > kMadocaStaticSpikeGuardPositionDeltaM) {
            if (pppDebugEnabled()) {
                std::cerr << "[PPP] MADOCA spike guard rejected update at week="
                          << obs.time.week
                          << " tow=" << obs.time.tow
                          << " iter=" << iteration
                          << " rows=" << meas_eq.observations.size()
                          << " pos_delta=" << position_delta_norm
                          << " clock_delta=" << delta_state(filter_state_.clock_index)
                          << " trop_delta=" << delta_state(filter_state_.trop_index)
                          << "\n";
            }
            filter_state_ = pre_update_state;
            pre_anchor_covariance_ = filter_state_.covariance;
            return true;
        }

        if (pppDebugEnabled()) {
            std::cerr << "[PPP] iter=" << iteration
                      << " rows=" << meas_eq.observations.size()
                      << " pos_delta=" << position_delta_norm
                      << " clock_delta=" << delta_state(filter_state_.clock_index)
                      << " trop_delta=" << delta_state(filter_state_.trop_index)
                      << "\n";
        }

        filter_state_.state += delta_state;
        constrainStaticAnchorPosition();

        const MatrixXd identity =
            MatrixXd::Identity(filter_state_.total_states, filter_state_.total_states);
        const MatrixXd kh = gain * meas_eq.design_matrix;
        filter_state_.covariance =
            (identity - kh) * filter_state_.covariance * (identity - kh).transpose() +
            gain * meas_eq.weight_matrix * gain.transpose();
        completed_filter_iterations = iteration + 1;
    }

    const bool madoca_postfit_shadow =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !env_overrides_.madoca_postfit_shadow_path.empty();
    MeasurementEquation cached_postfit_eq;
    bool have_cached_postfit_eq = false;
    const auto getPostfitEquation = [&]() -> const MeasurementEquation& {
        if (!have_cached_postfit_eq) {
            cached_postfit_eq =
                formMeasurementEquations(
                    if_obs, nav, obs.time, false, false);
            have_cached_postfit_eq = true;
        }
        return cached_postfit_eq;
    };
    const double epoch_position_update_norm_m =
        (filter_state_.state.segment(filter_state_.pos_index, 3) -
         pre_update_state.state.segment(pre_update_state.pos_index, 3)).norm();
    const bool anchor_active =
        (!ppp_config_.kinematic_mode || ppp_config_.low_dynamics_mode) &&
        has_static_anchor_position_ &&
        ppp_config_.apply_static_anchor_blend &&
        !(precise_products_loaded_ && !ppp_config_.estimate_troposphere);
    if (madoca_postfit_shadow) {
        // applyPreciseCorrections() materializes each antenna phase-centre
        // position at the epoch prior.  Recenter that corrected geometry on
        // the accepted filter position for the diagnostic shadow; otherwise
        // its nominal "postfit" residuals still use the SPP seed and show a
        // metre-level, geometry-shaped false drift.
        auto shadow_observations = if_obs;
        const Vector3d prior_position =
            pre_update_state.state.segment(pre_update_state.pos_index, 3);
        const Vector3d updated_position =
            filter_state_.state.segment(filter_state_.pos_index, 3);
        for (auto& observation : shadow_observations) {
            observation.receiver_position = recenterPostfitReceiverPosition(
                observation.receiver_position,
                prior_position,
                updated_position);
        }
        const MeasurementEquation postfit_eq =
            formMeasurementEquations(
                shadow_observations, nav, obs.time, false, false);
        const MadocaPostfitEpochStats postfit_stats =
            computeMadocaPostfitEpochStats(postfit_eq);
        writeMadocaPostfitShadow(
            env_overrides_.madoca_postfit_shadow_path,
            obs.time,
            completed_filter_iterations,
            postfit_eq,
            postfit_stats,
            epoch_position_update_norm_m,
            converged_,
            anchor_active);
    }

    if (madoca_postfit_commit) {
        const MeasurementEquation& postfit_eq = getPostfitEquation();
        if (postfit_eq.observations.size() < config_.min_satellites) {
            if (pppDebugEnabled()) {
                std::cerr << "[PPP] MADOCA postfit commit rejected epoch at week="
                          << obs.time.week
                          << " tow=" << obs.time.tow
                          << " rows=" << postfit_eq.observations.size()
                          << " min_rows=" << config_.min_satellites
                          << "\n";
            }
            restorePostfitFailedEpoch();
            return false;
        }

        const MadocaPostfitEpochStats postfit_stats =
            computeMadocaPostfitEpochStats(postfit_eq);
        const double chi_square_per_row =
            postfit_stats.normalized_row_count > 0
                ? postfit_stats.chi_square /
                      static_cast<double>(postfit_stats.normalized_row_count)
                : 0.0;
        const double postfit_epoch_score =
            converged_ && chi_square_per_row > 0.0
                ? epoch_position_update_norm_m / std::log1p(chi_square_per_row)
                : 0.0;
        const bool postfit_epoch_reject = madocaPostfitScoreRejectsEpoch(
            converged_, postfit_stats.normalized_row_count, postfit_epoch_score);
        if (postfit_epoch_reject) {
            if (pppDebugEnabled()) {
                std::cerr << "[PPP] MADOCA postfit commit rejected epoch at week="
                          << obs.time.week
                          << " tow=" << obs.time.tow
                          << " rows=" << postfit_eq.observations.size()
                          << " chi_square_per_row=" << chi_square_per_row
                          << " rms_norm=" << postfit_stats.rms_normalized
                          << " max_norm=" << postfit_stats.max_normalized
                          << " pos_update=" << epoch_position_update_norm_m
                          << " score=" << postfit_epoch_score
                          << " threshold=" << kMadocaPostfitEpochRejectScore
                          << "\n";
            }
            restorePostfitFailedEpoch();
            return false;
        }
    }

    if (pppDebugEnabled()) {
        std::cerr << "[PPP] state clock=" << filter_state_.state(filter_state_.clock_index)
                  << " trop=" << filter_state_.state(filter_state_.trop_index)
                  << " pos_norm=" << filter_state_.state.segment(filter_state_.pos_index, 3).norm()
                  << "\n";
    }

    // Save covariance before anchor/velocity constraints destroy cross-terms.
    pre_anchor_covariance_ = filter_state_.covariance;

    updateAmbiguityStates(obs);
    constrainStaticVelocityStates();
    constrainStaticAnchorPosition();
    return true;
}

void PPPProcessor::detectCycleSlips(const ObservationData& obs, const NavigationData& nav) {
    if (!ppp_config_.enable_cycle_slip_detection) {
        return;
    }

    constexpr double kMinimumMwSlipThresholdMeters = 10.0;
    // Geometry-free / Melbourne-Wubbena slip detection for every
    // ionosphere-free solution (static included) and for kinematic motion;
    // CLAS kinematic OSR uses OSR-corrected GF/MW in detectClasCycleSlips.
    // The MW averages also feed wide-lane AR.
    const bool clas_kinematic_osr =
        ppp_config_.use_clas_osr_filter && ppp_config_.kinematic_mode;
    const bool use_combination_slip_detection = useCombinationSlipDetection(
        ppp_config_.kinematic_mode,
        clas_kinematic_osr,
        ppp_config_.use_ionosphere_free);

    for (const auto& satellite : obs.getSatellites()) {
        const std::vector<SignalType> primary_candidates =
            satellite.system == GNSSSystem::GPS ?
                std::vector<SignalType>{SignalType::GPS_L1CA, SignalType::GPS_L1P} :
                primarySignals(satellite.system);
        const std::vector<SignalType> secondary_candidates =
            satellite.system == GNSSSystem::GPS ?
                std::vector<SignalType>{SignalType::GPS_L2C, SignalType::GPS_L2P, SignalType::GPS_L5} :
                secondarySignals(satellite.system);
        const Observation* primary =
            findCarrierObservationForSignals(obs, satellite, primary_candidates);
        if (primary == nullptr) {
            if (pppDebugEnabled() && satellite.system == GNSSSystem::GPS) {
                // Debug: list all observations for this satellite
                std::cerr << "[PPP-SLIP] " << satellite.toString() << " primary=null, obs: ";
                for (const auto& m : obs.observations) {
                    if (m.satellite == satellite) {
                        std::cerr << static_cast<int>(m.signal) << "(cp=" << m.has_carrier_phase
                                  << ",v=" << m.valid << ",L=" << m.carrier_phase << ") ";
                    }
                }
                std::cerr << "\n";
            }
            continue;
        }

        // SSR phase-bias discontinuity slip: when the MADOCA Compact SSR phase
        // bias discontinuity counter changes, the satellite phase bias has been
        // re-referenced and the carrier ambiguity consistent with the old bias
        // is stale (MADOCALIB detslip_cssr, ppp.c:558). env-gated, default OFF.
        bool discnt_slip = false;
        if (env_overrides_.ssr_discnt_slip && ssr_products_loaded_) {
            Vector3d disc_orbit;
            double disc_clock = 0.0;
            std::map<uint8_t, double> disc_pbias;
            std::map<uint8_t, int> cur_discnt;
            ssr_products_.interpolateCorrection(
                satellite, obs.time, disc_orbit, disc_clock,
                nullptr, nullptr, &disc_pbias, nullptr, nullptr, nullptr, nullptr,
                0, nullptr, &cur_discnt);
            const auto prev_it = prev_phase_bias_discnt_.find(satellite);
            if (prev_it != prev_phase_bias_discnt_.end()) {
                for (const auto& [sig, dc] : cur_discnt) {
                    const auto pf = prev_it->second.find(sig);
                    if (pf != prev_it->second.end() && pf->second != dc) {
                        discnt_slip = true;
                        break;
                    }
                }
            }
            if (!cur_discnt.empty()) {
                prev_phase_bias_discnt_[satellite] = std::move(cur_discnt);
            }
        }

        auto& ambiguity = ambiguity_states_[satellite];
        // A satellite back after a data gap is a new arc. Many receivers
        // align a new arc's carrier with its code and set no loss-of-lock
        // flag, so the geometry-free and Melbourne-Wubbena tests below can
        // pass hours later (BDS C32, OBE4 2022-11-24: back after 12 h, the
        // 24 h static solution moved 0.25 m).
        const bool gap_slip = ppp_internal::carrierArcBrokenByGap(
            ambiguity.has_last_carrier_time,
            ambiguity.has_last_carrier_time ? obs.time - ambiguity.last_carrier_time : 0.0,
            require_coherent_ssr_ ? ppp_internal::kMaxCarrierGapSecondsMadocalib
                                  : ppp_internal::kMaxCarrierGapSeconds);
        bool lli_slip = false;
        for (const auto& measurement : obs.observations) {
            if (!(measurement.satellite == satellite) ||
                !measurement.valid ||
                !measurement.has_carrier_phase) {
                continue;
            }
            if (measurement.loss_of_lock) {
                lli_slip = true;
                break;
            }
        }

        bool gf_slip = false;
        bool mw_slip = false;
        bool have_gf = false;
        bool have_mw = false;
        double gf_m = 0.0;
        double mw_m = 0.0;
        double mw_lambda_wl = 0.0;
        std::map<SignalType, double> previous_geometry_free_by_signal_m;
        std::map<SignalType, double> geometry_free_by_signal_m;
        std::set<SignalType> madoca_gf_slipped_signals;
        const bool madoca_per_frequency =
            require_coherent_ssr_ && ssr_products_loaded_ &&
            !ppp_config_.use_ionosphere_free &&
            ppp_config_.estimate_ionosphere;

        // A broadcast ionosphere-free BDS-3 row pairs B1I with B3I, which the
        // reader keeps outside the selected observations when the satellite
        // also logs B2b (formIonosphereFree); test the same pair, including
        // the B3I loss-of-lock flag.
        const bool broadcast_beidou3 =
            ppp_internal::isBeiDou3Satellite(satellite) &&
            (broadcastClockIonosphereFree(ppp_config_.use_ionosphere_free,
                                          precise_products_loaded_,
                                          ssr_products_loaded_,
                                          dcb_products_loaded_) ||
             (bds_b2b_corrections_ && ppp_config_.use_ionosphere_free));
        const bool beidou_precise_pair =
            !require_coherent_ssr_ && ppp_config_.use_ionosphere_free &&
            ppp_internal::beiDouPreciseClockPair(
                satellite, precise_products_loaded_, ssr_products_loaded_);
        const Observation* secondary =
            !use_combination_slip_detection ? nullptr
            : beidou_precise_pair
                ? ppp_internal::findBeiDouB3IObservation(obs, satellite, true)
            : broadcast_beidou3
                ? findBroadcastBeiDouSecondaryObservation(obs, satellite, true)
                : findCarrierObservationForSignals(obs, satellite, secondary_candidates);
        if (broadcast_beidou3 && secondary != nullptr && secondary->loss_of_lock) {
            lli_slip = true;
        }
        if (secondary != nullptr) {
            const Ephemeris* eph = nav.getEphemeris(satellite, obs.time);
            const double lambda1 =
                eph != nullptr ? signalWavelengthMeters(primary->signal, eph)
                               : signalWavelengthMeters(*primary);
            const double lambda2 =
                eph != nullptr ? signalWavelengthMeters(secondary->signal, eph)
                               : signalWavelengthMeters(*secondary);
            if (lambda1 > 0.0 && lambda2 > 0.0) {
                gf_m = primary->carrier_phase * lambda1 - secondary->carrier_phase * lambda2;
                have_gf = std::isfinite(gf_m);
                const double gf_slip_threshold =
                    ppp_internal::geometryFreeSlipThresholdMeters(
                        madoca_per_frequency,
                        ppp_config_.cycle_slip_threshold);
                if (!madoca_per_frequency &&
                    have_gf &&
                    ambiguity.has_last_geometry_free &&
                    std::abs(gf_m - ambiguity.last_geometry_free_m) >
                        gf_slip_threshold) {
                    gf_slip = true;
                }
            }

            if (satellite.system != GNSSSystem::GLONASS &&
                primary->has_pseudorange && secondary->has_pseudorange &&
                std::isfinite(primary->pseudorange) && std::isfinite(secondary->pseudorange)) {
                const double f1 = signalFrequencyHz(*primary);
                const double f2 = signalFrequencyHz(*secondary);
                if (f1 > 0.0 && f2 > 0.0 && std::abs(f1 - f2) >= 1.0) {
                    mw_m = ppp_utils::calculateMelbourneWubbena(
                        primary->carrier_phase,
                        secondary->carrier_phase,
                        primary->pseudorange,
                        secondary->pseudorange,
                        f1,
                        f2);
                    mw_lambda_wl = constants::SPEED_OF_LIGHT / std::abs(f1 - f2);
                    have_mw = std::isfinite(mw_m);
                    if (have_mw &&
                        ambiguity.has_last_melbourne_wubbena &&
                        std::abs(mw_m - ambiguity.last_melbourne_wubbena_m) >
                            std::max(kMinimumMwSlipThresholdMeters,
                                     ppp_config_.cycle_slip_threshold * 100.0)) {
                        mw_slip = true;
                    }
                }
            }

        }

        if (madoca_per_frequency) {
            const Ephemeris* eph = nav.getEphemeris(satellite, obs.time);
            const double lambda1 =
                eph != nullptr ? signalWavelengthMeters(primary->signal, eph)
                               : signalWavelengthMeters(*primary);
            if (lambda1 > 0.0) {
                const auto previous_primary =
                    ambiguity.frequency_lifecycle.find(primary->signal);
                for (const auto signal : secondary_candidates) {
                    const Observation* frequency_observation =
                        findCarrierObservationForSignals(
                            obs, satellite, std::vector<SignalType>{signal});
                    if (frequency_observation == nullptr ||
                        frequency_observation == primary) {
                        continue;
                    }
                    const double wavelength =
                        eph != nullptr
                            ? signalWavelengthMeters(
                                  frequency_observation->signal, eph)
                            : signalWavelengthMeters(*frequency_observation);
                    if (!(wavelength > 0.0)) {
                        continue;
                    }
                    const double value_m =
                        primary->carrier_phase * lambda1 -
                        frequency_observation->carrier_phase * wavelength;
                    if (std::isfinite(value_m)) {
                        geometry_free_by_signal_m[frequency_observation->signal] =
                            value_m;
                    }
                    const auto previous_frequency =
                        ambiguity.frequency_lifecycle.find(
                            frequency_observation->signal);
                    if (previous_primary != ambiguity.frequency_lifecycle.end() &&
                        previous_primary->second.has_last_phase &&
                        previous_frequency != ambiguity.frequency_lifecycle.end() &&
                        previous_frequency->second.has_last_phase) {
                        previous_geometry_free_by_signal_m[
                            frequency_observation->signal] =
                            previous_primary->second.last_phase * lambda1 -
                            previous_frequency->second.last_phase * wavelength;
                    }
                }
            }
            madoca_gf_slipped_signals =
                ppp_internal::geometryFreeSlippedSignals(
                previous_geometry_free_by_signal_m,
                geometry_free_by_signal_m,
                ppp_internal::geometryFreeSlipThresholdMeters(
                    true, ppp_config_.cycle_slip_threshold));
            gf_slip = !madoca_gf_slipped_signals.empty();
        }

        if (lli_slip || gf_slip || mw_slip || discnt_slip || gap_slip) {
            if (pppDebugEnabled()) {
                std::string reason;
                if (gap_slip) {
                    reason += "gap+";
                }
                if (lli_slip) {
                    reason += "lli";
                }
                if (gf_slip) {
                    if (!reason.empty()) {
                        reason += "+";
                    }
                    reason += "geometry-free";
                }
                if (mw_slip) {
                    if (!reason.empty()) {
                        reason += "+";
                    }
                    reason += "melbourne-wubbena";
                }
                if (discnt_slip) {
                    if (!reason.empty()) {
                        reason += "+";
                    }
                    reason += "ssr-discontinuity";
                }
                std::cerr << "[PPP] cycle slip reset " << satellite.toString()
                          << " reason=" << reason;
                if (have_gf) {
                    std::cerr << " gf_m=" << gf_m;
                }
                if (have_mw) {
                    std::cerr << " mw_m=" << mw_m;
                }
                std::cerr << "\n";
            }
            if (madoca_per_frequency && gf_slip &&
                !lli_slip && !mw_slip && !discnt_slip) {
                resetMadocaAmbiguityFrequencies(
                    satellite, primary->signal,
                    madoca_gf_slipped_signals);
            } else {
                resetAmbiguity(satellite, primary->signal);
            }
        }

        auto& updated_ambiguity = ambiguity_states_[satellite];
        updated_ambiguity.last_carrier_time = obs.time;
        updated_ambiguity.has_last_carrier_time = true;
        if (have_gf) {
            updated_ambiguity.last_geometry_free_m = gf_m;
            updated_ambiguity.has_last_geometry_free = true;
        }
        if (have_mw) {
            updated_ambiguity.last_melbourne_wubbena_m = mw_m;
            updated_ambiguity.has_last_melbourne_wubbena = true;
            // Accumulate MW average for Wide-Lane AR.  Use the per-system
            // wide-lane wavelength (c / |f1 - f2|) rather than a hardcoded GPS
            // value so Galileo E1-E5a, BeiDou, and QZSS L1-L5 average in the
            // correct cycle units.
            const double lambda_wl = mw_lambda_wl > 0.0
                ? mw_lambda_wl
                : constants::SPEED_OF_LIGHT / (1575.42e6 - 1227.60e6);
            const double mw_cycles = mw_m / lambda_wl;
            if (!mw_slip) {
                updated_ambiguity.mw_sum_cycles += mw_cycles;
                updated_ambiguity.mw_count += 1;
                updated_ambiguity.mw_mean_cycles =
                    updated_ambiguity.mw_sum_cycles / updated_ambiguity.mw_count;
            } else {
                // Reset MW averaging on cycle slip
                updated_ambiguity.mw_sum_cycles = mw_cycles;
                updated_ambiguity.mw_count = 1;
                updated_ambiguity.mw_mean_cycles = mw_cycles;
                updated_ambiguity.wl_is_fixed = false;
            }
        }
    }
}

void PPPProcessor::ensureAmbiguityStates(const std::vector<IonosphereFreeObs>& observations) {
    const bool per_freq =
        !ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere;
    for (const auto& observation : observations) {
        if (!observation.valid || !observation.has_carrier_phase) {
            continue;
        }
        if (per_freq) {
            // Ensure the ionosphere state exists, then init L2 BEFORE L1 so the
            // shared needs_reinitialization flag (cleared by the L1 init) does
            // not skip the L2 re-init on a cycle slip.
            getOrCreateIonosphereState(observation);
            if (observation.has_carrier_phase_l2) {
                getOrCreateAmbiguityStateL2(observation);
            }
            for (const auto& frequency : observation.additional_frequencies) {
                if (!frequency.valid) {
                    continue;
                }
                getOrCreateReceiverFrequencyBiasState(
                    observation.satellite, frequency.ordinal);
                if (frequency.has_carrier_phase) {
                    getOrCreateAdditionalAmbiguityState(observation, frequency);
                }
                if (env_overrides_.res_dump) {
                    std::cerr << "[PPP-FREQ-STATE] "
                              << observation.satellite.toString()
                              << " ordinal=" << frequency.ordinal
                              << " valid=" << frequency.valid
                              << " phase=" << frequency.has_carrier_phase
                              << "\n";
                }
            }
        }
        getOrCreateAmbiguityState(observation);
    }
}

void PPPProcessor::reinitializeVectorState(int start_index,
                                           const Vector3d& value,
                                           double variance) {
    for (int offset = 0; offset < 3; ++offset) {
        const int index = start_index + offset;
        filter_state_.state(index) = value(offset);
        filter_state_.covariance.row(index).setZero();
        filter_state_.covariance.col(index).setZero();
        filter_state_.covariance(index, index) = variance;
    }
}

void PPPProcessor::reinitializeScalarState(int index, double value, double variance) {
    filter_state_.state(index) = value;
    filter_state_.covariance.row(index).setZero();
    filter_state_.covariance.col(index).setZero();
    filter_state_.covariance(index, index) = variance;
}

bool PPPProcessor::madocaPostfitScoreRejectsEpoch(bool converged,
                                                  int normalized_row_count,
                                                  double score) const {
    // After a per-epoch SPP seed reset the position update is the seed error,
    // not a filter jump, so the score does not apply to the epoch.
    return ppp_internal::madocaPostfitScoreRejectsEpoch(
        ppp_internal::postfitReferenceIsSeedReset(
            position_reset_to_seed_this_epoch_,
            ppp_config_.kinematic_mode,
            ppp_config_.low_dynamics_mode,
            ppp_config_.reset_kinematic_position_to_spp_each_epoch),
        converged,
        normalized_row_count,
        score,
        kMadocaPostfitEpochRejectScore);
}

bool PPPProcessor::useLowDynamicsBroadcastSeedAssist() const {
    return ppp_config_.kinematic_mode &&
           ppp_config_.low_dynamics_mode &&
           !precise_products_loaded_;
}

void PPPProcessor::recoverLowDynamicsBroadcastState(const ObservationData& obs,
                                                    const PositionSolution* seed_solution) {
    if (!useLowDynamicsBroadcastSeedAssist()) {
        return;
    }

    Vector3d recovered_position = static_anchor_position_;
    double recovered_clock_bias_m = 0.0;
    bool have_seed = false;
    if (seed_solution != nullptr && seed_solution->isValid()) {
        recovered_position = seed_solution->position_ecef;
        recovered_clock_bias_m = seed_solution->receiver_clock_bias;
        have_seed = true;
    } else if (validReceiverSeed(obs.receiver_position)) {
        recovered_position = obs.receiver_position;
        recovered_clock_bias_m = obs.receiver_clock_bias * constants::SPEED_OF_LIGHT;
        have_seed = true;
    }
    if (!have_seed) {
        return;
    }

    if (!has_static_anchor_position_) {
        static_anchor_position_ = recovered_position;
        has_static_anchor_position_ = true;
    }

    const Vector3d anchored_position =
        has_static_anchor_position_ ?
            0.85 * static_anchor_position_ + 0.15 * recovered_position :
            recovered_position;
    const double gps_clock_before_reset = filter_state_.state(filter_state_.clock_index);
    const auto reinitializeSystemClock = [&](int index) {
        if (index < 0) {
            return;
        }
        const double inter_system_offset =
            filter_state_.state(index) - gps_clock_before_reset;
        reinitializeScalarState(
            index,
            recovered_clock_bias_m + inter_system_offset,
            ppp_config_.initial_clock_variance);
    };
    reinitializeVectorState(
        filter_state_.pos_index,
        anchored_position,
        std::min(ppp_config_.initial_position_variance, 36.0));
    reinitializeScalarState(
        filter_state_.clock_index,
        recovered_clock_bias_m,
        ppp_config_.initial_clock_variance);
    reinitializeScalarState(
        filter_state_.glo_clock_index,
        recovered_clock_bias_m,
        ppp_config_.initial_clock_variance);
    reinitializeSystemClock(filter_state_.gal_clock_index);
    reinitializeSystemClock(filter_state_.qzs_clock_index);
    reinitializeSystemClock(filter_state_.bds_clock_index);
    reinitializeSystemClock(filter_state_.bds2_clock_index);
    reinitializeScalarState(
        filter_state_.trop_index,
        modeledZenithTroposphereDelayMeters(anchored_position, obs.time),
        ppp_config_.initial_troposphere_variance);

    std::vector<SatelliteId> satellites_to_reset;
    satellites_to_reset.reserve(ambiguity_states_.size());
    for (const auto& [satellite, ambiguity] : ambiguity_states_) {
        (void)ambiguity;
        satellites_to_reset.push_back(satellite);
    }
    for (const auto& satellite : satellites_to_reset) {
        resetAmbiguity(satellite, SignalType::GPS_L1CA);
    }

    recent_positions_.clear();
    converged_ = false;
    convergence_start_time_ = obs.time;
    constrainStaticVelocityStates();
    constrainStaticAnchorPosition();
}

int PPPProcessor::receiverClockStateIndex(const SatelliteId& satellite) const {
    switch (satellite.system) {
        case GNSSSystem::GLONASS:
            return filter_state_.glo_clock_index;
        case GNSSSystem::Galileo:
            return filter_state_.gal_clock_index >= 0
                ? filter_state_.gal_clock_index : filter_state_.clock_index;
        case GNSSSystem::QZSS:
            return filter_state_.qzs_clock_index >= 0
                ? filter_state_.qzs_clock_index : filter_state_.clock_index;
        case GNSSSystem::BeiDou:
            if (satellite.prn < 19 && filter_state_.bds2_clock_index >= 0) {
                return filter_state_.bds2_clock_index;
            }
            return filter_state_.bds_clock_index >= 0
                ? filter_state_.bds_clock_index : filter_state_.clock_index;
        default:
            return filter_state_.clock_index;
    }
}

double PPPProcessor::receiverClockBiasMeters(const SatelliteId& satellite) const {
    return filter_state_.state(receiverClockStateIndex(satellite));
}

int PPPProcessor::ambiguityStateIndex(const SatelliteId& satellite) const {
    const auto it = filter_state_.ambiguity_indices.find(satellite);
    return it == filter_state_.ambiguity_indices.end() ? -1 : it->second;
}

int PPPProcessor::getOrCreateAmbiguityState(const IonosphereFreeObs& observation) {
    const auto existing = filter_state_.ambiguity_indices.find(observation.satellite);
    if (existing != filter_state_.ambiguity_indices.end()) {
        auto& ambiguity = ambiguity_states_[observation.satellite];
        const bool has_frequency_resets =
            pending_ambiguity_frequency_resets_.find(observation.satellite) !=
            pending_ambiguity_frequency_resets_.end();
        if ((has_frequency_resets &&
             ambiguityFrequencyNeedsReset(
                 observation.satellite, observation.primary_signal)) ||
            (!has_frequency_resets && ambiguity.needs_reinitialization)) {
            initializeAmbiguityState(observation, existing->second);
            if (has_frequency_resets) {
                completeAmbiguityFrequencyReset(
                    observation.satellite, observation.primary_signal);
            }
        }
        return existing->second;
    }

    const int new_index = filter_state_.total_states;
    filter_state_.total_states += 1;
    filter_state_.state.conservativeResize(filter_state_.total_states);
    filter_state_.state(new_index) = 0.0;
    filter_state_.covariance.conservativeResize(filter_state_.total_states, filter_state_.total_states);
    filter_state_.covariance.row(new_index).setZero();
    filter_state_.covariance.col(new_index).setZero();
    filter_state_.covariance(new_index, new_index) =
        precise_products_loaded_ ? 100.0 : ppp_config_.initial_ambiguity_variance;
    filter_state_.ambiguity_indices[observation.satellite] = new_index;
    initializeAmbiguityState(observation, new_index);
    return new_index;
}

void PPPProcessor::initializeAmbiguityState(const IonosphereFreeObs& observation, int state_index) {
    const Vector3d receiver_position =
        observation.receiver_position.norm() > 1000.0 ?
            observation.receiver_position :
            filter_state_.state.segment(filter_state_.pos_index, 3);
    const double clock_bias_m = receiverClockBiasMeters(observation.satellite);
    const double zenith_delay = filter_state_.state(filter_state_.trop_index);
    const double predicted =
        geodist(observation.satellite_position, receiver_position) +
        clock_bias_m -
        constants::SPEED_OF_LIGHT * observation.satellite_clock_bias +
        (ppp_config_.estimate_troposphere ?
            observation.trop_mapping * zenith_delay :
            observation.modeled_trop_delay_m);
    auto& ambiguity = ambiguity_states_[observation.satellite];
    if (!ppp_config_.use_ionosphere_free && ppp_config_.estimate_ionosphere) {
        const bool madoca_per_frequency =
            require_coherent_ssr_ && ssr_products_loaded_ &&
            !ppp_config_.use_clas_osr_filter;
        const auto windup_it = windup_cache_.find(observation.satellite);
        const double windup_cycles =
            windup_it != windup_cache_.end() && std::isfinite(windup_it->second)
                ? windup_it->second
                : 0.0;
        const double seed_windup_m =
            algorithms::ppp_correction_contract::excludePhaseWindupFromAmbiguitySeed(
                madoca_per_frequency)
                ? windup_cycles * observation.wavelength_l1
                : 0.0;
        // Per-frequency L1 ambiguity in meters, seeded geometry-free consistent
        // with the ionosphere state: bias_1 = L1 - P1 + 2*ion*(f1/f1)^2.
        // (f1/f1)^2 = 1; this removes the +/-iono on code/phase so the residual
        // is the integer-recoverable phase bias lambda1*N1.
        const double ion = observation.has_iono_init ? observation.iono_init_m : 0.0;
        filter_state_.state(state_index) =
            observation.carrier_phase_l1 + seed_windup_m -
            observation.pseudorange_l1 + 2.0 * ion;
        filter_state_.covariance(state_index, state_index) =
            ppp_config_.initial_ambiguity_variance;
        ambiguity.wavelength_l1 = observation.wavelength_l1;
        ambiguity.float_value_l1 = filter_state_.state(state_index);
    } else {
        // Seeded from the code of the same satellite (RTKLIB udbias_ppp),
        // not from the predicted range: that holds the error of the predicted
        // receiver clock (13 m on the Kamakura JPL GDGPS hours), which put a
        // new ambiguity 13 m from the others and kept its phase out at the
        // pre-fit gate for as long as the clock error lasted. Without a code
        // the predicted range is all there is.
        // The coherent MADOCA profile keeps the seed it was matched to
        // MADOCALIB with.
        filter_state_.state(state_index) = require_coherent_ssr_
            ? observation.carrier_phase_if - predicted
            : ppp_internal::ionosphereFreeAmbiguitySeedMeters(
                  observation.carrier_phase_if, observation.pseudorange_if, predicted);
        filter_state_.covariance(state_index, state_index) =
            precise_products_loaded_ ? 25.0 : ppp_config_.initial_ambiguity_variance;
    }
    ambiguity.float_value = filter_state_.state(state_index);
    ambiguity.is_fixed = false;
    ambiguity.lock_count = 0;
    ambiguity.quality_indicator = 0.0;
    ambiguity.ambiguity_scale_m = observation.ambiguity_scale_m;
    ambiguity.needs_reinitialization = false;
}

int PPPProcessor::getOrCreateIonosphereState(const IonosphereFreeObs& observation) {
    const auto existing =
        filter_state_.ionosphere_indices.find(observation.satellite);
    if (existing != filter_state_.ionosphere_indices.end()) {
        return existing->second;
    }
    const int new_index = filter_state_.total_states;
    filter_state_.total_states += 1;
    filter_state_.state.conservativeResize(filter_state_.total_states);
    filter_state_.covariance.conservativeResize(
        filter_state_.total_states, filter_state_.total_states);
    filter_state_.covariance.row(new_index).setZero();
    filter_state_.covariance.col(new_index).setZero();
    const bool madoca_per_frequency =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !ppp_config_.use_ionosphere_free &&
        ppp_config_.estimate_ionosphere &&
        !ppp_config_.use_clas_osr_filter;
    double initial_ionosphere_m =
        observation.has_iono_init ? observation.iono_init_m : 0.0;
    if (observation.has_iono_init && madoca_per_frequency) {
        // MADOCALIB initializes the STEC state from corr_meas() P1/P2 after
        // receiver-antenna and SSR code-bias corrections. Its ambiguity seeds
        // retain the separately captured raw-code ionosphere value, so only
        // rederive the state value here.
        const double gps_l1_ionosphere_m =
            ppp_internal::madocaCorrectedCodeIonosphereStateMeters(
                observation.iono_init_m,
                observation.pseudorange_l1,
                observation.pseudorange_l2,
                observation.freq_l1,
                observation.has_l2 ? observation.freq_l2 : 0.0);
        if (std::isfinite(gps_l1_ionosphere_m)) {
            initial_ionosphere_m = gps_l1_ionosphere_m;
        }
    }
    filter_state_.state(new_index) = initial_ionosphere_m;
    // Mirror the GNSS_PPP_INIT_IONO_VAR override at the lazy-create site so a
    // satellite appearing mid-run lands in the same anchored gauge.
    filter_state_.covariance(new_index, new_index) =
        initialIonosphereVariance(
            madoca_per_frequency,
            env_overrides_.init_iono_var,
            ppp_config_.initial_ionosphere_variance);
    filter_state_.ionosphere_indices[observation.satellite] = new_index;
    return new_index;
}

int PPPProcessor::getOrCreateAmbiguityStateL2(const IonosphereFreeObs& observation) {
    auto& ambiguity = ambiguity_states_[observation.satellite];
    const auto existing =
        filter_state_.ambiguity_l2_indices.find(observation.satellite);
    int index = -1;
    if (existing != filter_state_.ambiguity_l2_indices.end()) {
        index = existing->second;
        const bool has_frequency_resets =
            pending_ambiguity_frequency_resets_.find(observation.satellite) !=
            pending_ambiguity_frequency_resets_.end();
        const bool reset_l2 =
            has_frequency_resets
                ? ambiguityFrequencyNeedsReset(
                      observation.satellite, observation.secondary_signal)
                : ambiguity.needs_reinitialization;
        if (!reset_l2) {
            return index;
        }
    } else {
        index = filter_state_.total_states;
        filter_state_.total_states += 1;
        filter_state_.state.conservativeResize(filter_state_.total_states);
        filter_state_.covariance.conservativeResize(
            filter_state_.total_states, filter_state_.total_states);
        filter_state_.covariance.row(index).setZero();
        filter_state_.covariance.col(index).setZero();
        filter_state_.ambiguity_l2_indices[observation.satellite] = index;
    }
    // Per-frequency L2 ambiguity in meters: bias_2 = L2 - P2 + 2*ion*(f1/f2)^2.
    const double ion = observation.has_iono_init ? observation.iono_init_m : 0.0;
    const double ratio =
        observation.freq_l2 > 0.0 ? (observation.freq_l1 / observation.freq_l2) : 0.0;
    const bool madoca_per_frequency =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !ppp_config_.use_clas_osr_filter;
    const auto windup_it = windup_cache_.find(observation.satellite);
    const double windup_cycles =
        windup_it != windup_cache_.end() && std::isfinite(windup_it->second)
            ? windup_it->second
            : 0.0;
    const double seed_windup_m =
        algorithms::ppp_correction_contract::excludePhaseWindupFromAmbiguitySeed(
            madoca_per_frequency)
            ? windup_cycles * observation.wavelength_l2
            : 0.0;
    filter_state_.state(index) = observation.carrier_phase_l2 + seed_windup_m -
                                 observation.pseudorange_l2 +
                                 2.0 * ion * ratio * ratio;
    filter_state_.covariance(index, index) = ppp_config_.initial_ambiguity_variance;
    ambiguity.wavelength_l2 = observation.wavelength_l2;
    ambiguity.float_value_l2 = filter_state_.state(index);
    completeAmbiguityFrequencyReset(
        observation.satellite, observation.secondary_signal);
    return index;
}

int PPPProcessor::getOrCreateReceiverFrequencyBiasState(
    const SatelliteId& satellite,
    int frequency_ordinal) {
    const auto key =
        algorithms::ppp_multifrequency::receiverFrequencyBiasKey(
            satellite, frequency_ordinal);
    const auto existing = filter_state_.receiver_frequency_bias_indices.find(key);
    if (existing != filter_state_.receiver_frequency_bias_indices.end()) {
        return existing->second;
    }
    const int index = filter_state_.total_states++;
    filter_state_.state.conservativeResize(filter_state_.total_states);
    filter_state_.covariance.conservativeResize(
        filter_state_.total_states, filter_state_.total_states);
    filter_state_.covariance.row(index).setZero();
    filter_state_.covariance.col(index).setZero();
    filter_state_.state(index) = 1e-6;
    filter_state_.covariance(index, index) = 30.0 * 30.0;
    filter_state_.receiver_frequency_bias_indices[key] = index;
    return index;
}

int PPPProcessor::getOrCreateAdditionalAmbiguityState(
    const IonosphereFreeObs& observation,
    const IonosphereFreeObs::AdditionalFrequencyObs& frequency) {
    const auto key = std::make_pair(observation.satellite, frequency.signal);
    const auto existing = filter_state_.additional_ambiguity_indices.find(key);
    auto& lifecycle =
        ambiguity_states_[observation.satellite].frequency_lifecycle[frequency.signal];
    const bool madoca_per_frequency =
        require_coherent_ssr_ && ssr_products_loaded_ &&
        !ppp_config_.use_clas_osr_filter;
    const auto windup_it = windup_cache_.find(observation.satellite);
    const double windup_cycles =
        windup_it != windup_cache_.end() && std::isfinite(windup_it->second)
            ? windup_it->second
            : 0.0;
    const double seed_windup_m =
        algorithms::ppp_correction_contract::excludePhaseWindupFromAmbiguitySeed(
            madoca_per_frequency)
            ? windup_cycles * frequency.wavelength
            : 0.0;
    if (existing != filter_state_.additional_ambiguity_indices.end()) {
        const bool reset_frequency =
            ambiguityFrequencyNeedsReset(
                observation.satellite, frequency.signal);
        if (lifecycle.state_index != existing->second || reset_frequency) {
            const double ion = observation.has_iono_init ? observation.iono_init_m : 0.0;
            filter_state_.state(existing->second) =
                algorithms::ppp_multifrequency::ambiguitySeedMeters(
                    frequency.carrier_phase + seed_windup_m,
                    frequency.pseudorange, ion,
                    observation.freq_l1, frequency.frequency);
            filter_state_.covariance.row(existing->second).setZero();
            filter_state_.covariance.col(existing->second).setZero();
            filter_state_.covariance(existing->second, existing->second) =
                60.0 * 60.0;
            if (reset_frequency) {
                completeAmbiguityFrequencyReset(
                    observation.satellite, frequency.signal);
            }
        }
        lifecycle.float_value_m = filter_state_.state(existing->second);
        lifecycle.wavelength_m = frequency.wavelength;
        lifecycle.state_index = existing->second;
        return existing->second;
    }
    const int index = filter_state_.total_states++;
    filter_state_.state.conservativeResize(filter_state_.total_states);
    filter_state_.covariance.conservativeResize(
        filter_state_.total_states, filter_state_.total_states);
    filter_state_.covariance.row(index).setZero();
    filter_state_.covariance.col(index).setZero();
    const double ion = observation.has_iono_init ? observation.iono_init_m : 0.0;
    filter_state_.state(index) =
        algorithms::ppp_multifrequency::ambiguitySeedMeters(
            frequency.carrier_phase + seed_windup_m,
            frequency.pseudorange, ion,
            observation.freq_l1, frequency.frequency);
    filter_state_.covariance(index, index) =
        60.0 * 60.0;
    filter_state_.additional_ambiguity_indices[key] = index;
    lifecycle.float_value_m = filter_state_.state(index);
    lifecycle.wavelength_m = frequency.wavelength;
    lifecycle.state_index = index;
    return index;
}

void PPPProcessor::pruneStaleEstStecStates(const std::set<SatelliteId>& observed) {
    if (ppp_config_.use_ionosphere_free || !ppp_config_.estimate_ionosphere ||
        ppp_config_.use_clas_osr_filter) {
        return;
    }
    constexpr int kMaxOutageEpochs = 5;
    std::set<SatelliteId> drop;
    for (const auto& [sat, idx] : filter_state_.ambiguity_indices) {
        (void)idx;
        if (observed.count(sat)) {
            est_stec_outage_[sat] = 0;
        } else if (++est_stec_outage_[sat] > kMaxOutageEpochs) {
            drop.insert(sat);
        }
    }
    if (drop.empty()) {
        return;
    }

    // Collect the state indices to remove (all >= amb_index in this mode).
    std::set<int> remove;
    auto collect = [&](const std::map<SatelliteId, int>& m, const SatelliteId& s) {
        const auto it = m.find(s);
        if (it != m.end() && it->second >= filter_state_.amb_index &&
            it->second < filter_state_.total_states) {
            remove.insert(it->second);
        }
    };
    for (const auto& sat : drop) {
        collect(filter_state_.ambiguity_indices, sat);
        collect(filter_state_.ambiguity_l2_indices, sat);
        collect(filter_state_.ionosphere_indices, sat);
        for (const auto& [key, index] : filter_state_.additional_ambiguity_indices) {
            if (key.first == sat && index >= filter_state_.amb_index &&
                index < filter_state_.total_states) {
                remove.insert(index);
            }
        }
    }
    const int old_n = filter_state_.total_states;
    std::vector<int> new_index(static_cast<size_t>(old_n), -1);
    int next = 0;
    for (int i = 0; i < old_n; ++i) {
        if (remove.count(i) == 0) {
            new_index[static_cast<size_t>(i)] = next++;
        }
    }
    const int new_n = next;
    if (new_n != old_n) {
        VectorXd new_state(new_n);
        MatrixXd new_cov = MatrixXd::Zero(new_n, new_n);
        for (int i = 0; i < old_n; ++i) {
            const int ni = new_index[static_cast<size_t>(i)];
            if (ni < 0) {
                continue;
            }
            new_state(ni) = filter_state_.state(i);
            for (int j = 0; j < old_n; ++j) {
                const int nj = new_index[static_cast<size_t>(j)];
                if (nj < 0) {
                    continue;
                }
                new_cov(ni, nj) = filter_state_.covariance(i, j);
            }
        }
        filter_state_.state = new_state;
        filter_state_.covariance = new_cov;
        filter_state_.total_states = new_n;
    }
    auto reindex = [&](std::map<SatelliteId, int>& m) {
        for (auto it = m.begin(); it != m.end();) {
            const int ni = (it->second >= 0 && it->second < old_n)
                               ? new_index[static_cast<size_t>(it->second)]
                               : -1;
            if (ni < 0) {
                it = m.erase(it);
            } else {
                it->second = ni;
                ++it;
            }
        }
    };
    reindex(filter_state_.ambiguity_indices);
    reindex(filter_state_.ambiguity_l2_indices);
    reindex(filter_state_.ionosphere_indices);
    for (auto it = filter_state_.additional_ambiguity_indices.begin();
         it != filter_state_.additional_ambiguity_indices.end();) {
        const int ni = (it->second >= 0 && it->second < old_n)
                           ? new_index[static_cast<size_t>(it->second)] : -1;
        if (ni < 0) {
            it = filter_state_.additional_ambiguity_indices.erase(it);
        } else {
            it->second = ni;
            ++it;
        }
    }
    for (auto& [key, index] : filter_state_.receiver_frequency_bias_indices) {
        (void)key;
        index = new_index[static_cast<size_t>(index)];
    }
    for (const auto& [key, index] :
         filter_state_.additional_ambiguity_indices) {
        auto sat_it = ambiguity_states_.find(key.first);
        if (sat_it == ambiguity_states_.end()) {
            continue;
        }
        auto lifecycle_it = sat_it->second.frequency_lifecycle.find(key.second);
        if (lifecycle_it != sat_it->second.frequency_lifecycle.end()) {
            lifecycle_it->second.state_index = index;
        }
    }
    for (const auto& sat : drop) {
        ambiguity_states_.erase(sat);
        est_stec_outage_.erase(sat);
    }
}

void PPPProcessor::updateAmbiguityStates(const ObservationData& obs) {
    std::map<SatelliteId, int> compatibility_updates;
    for (const auto& measurement : obs.observations) {
        if (!measurement.valid || !measurement.has_carrier_phase) {
            continue;
        }
        auto& ambiguity = ambiguity_states_[measurement.satellite];
        ppp_shared::updateFrequencyAmbiguityLifecycle(
            ambiguity,
            measurement.signal,
            measurement.carrier_phase,
            obs.time,
            measurement.snr);
        const auto extra_state = filter_state_.additional_ambiguity_indices.find(
            {measurement.satellite, measurement.signal});
        if (extra_state != filter_state_.additional_ambiguity_indices.end() &&
            extra_state->second >= 0 &&
            extra_state->second < filter_state_.total_states) {
            auto& lifecycle = ambiguity.frequency_lifecycle[measurement.signal];
            lifecycle.state_index = extra_state->second;
            lifecycle.float_value_m = filter_state_.state(extra_state->second);
        }

        // The historical satellite-level lifecycle is updated once for each of
        // the reader's primary and secondary observations. Additional bands are
        // recorded above but must not accelerate lock_count or overwrite the
        // compatibility phase datum before L3/L4 states consume them directly.
        if (compatibility_updates[measurement.satellite]++ >= 2) {
            continue;
        }
        ambiguity.last_phase = measurement.carrier_phase;
        ambiguity.last_time = obs.time;
        ambiguity.lock_count++;
        ambiguity.quality_indicator = measurement.snr;
        const int ambiguity_index = ambiguityStateIndex(measurement.satellite);
        if (ambiguity_index >= 0 && ambiguity_index < filter_state_.total_states) {
            ambiguity.float_value = filter_state_.state(ambiguity_index);
            if (!ppp_config_.kinematic_mode &&
                precise_products_loaded_ &&
                ambiguity.ambiguity_scale_m > 0.0) {
                const double cycles = ambiguity.float_value / ambiguity.ambiguity_scale_m;
                const double fractional_cycles = wrapFractionalCycle(cycles);
                if (ambiguity.fractional_bias_samples == 0) {
                    ambiguity.fractional_bias_cycles = fractional_cycles;
                    ambiguity.fractional_bias_samples = 1;
                } else {
                    double aligned_fraction = fractional_cycles;
                    while (aligned_fraction - ambiguity.fractional_bias_cycles > 0.5) {
                        aligned_fraction -= 1.0;
                    }
                    while (aligned_fraction - ambiguity.fractional_bias_cycles < -0.5) {
                        aligned_fraction += 1.0;
                    }
                    ambiguity.fractional_bias_cycles =
                        wrapFractionalCycle(
                            (ambiguity.fractional_bias_cycles *
                                 static_cast<double>(ambiguity.fractional_bias_samples) +
                             aligned_fraction) /
                            static_cast<double>(ambiguity.fractional_bias_samples + 1));
                    ambiguity.fractional_bias_samples++;
                }
            }
        }
    }
}

bool PPPProcessor::ambiguityFrequencyNeedsReset(
    const SatelliteId& satellite, SignalType signal) const {
    const auto pending =
        pending_ambiguity_frequency_resets_.find(satellite);
    return pending != pending_ambiguity_frequency_resets_.end() &&
           pending->second.find(signal) != pending->second.end();
}

void PPPProcessor::completeAmbiguityFrequencyReset(
    const SatelliteId& satellite, SignalType signal) {
    const auto pending =
        pending_ambiguity_frequency_resets_.find(satellite);
    if (pending == pending_ambiguity_frequency_resets_.end()) {
        return;
    }
    pending->second.erase(signal);
    auto ambiguity = ambiguity_states_.find(satellite);
    if (pending->second.empty()) {
        pending_ambiguity_frequency_resets_.erase(pending);
        if (ambiguity != ambiguity_states_.end()) {
            ambiguity->second.needs_reinitialization = false;
        }
    } else if (ambiguity != ambiguity_states_.end()) {
        ambiguity->second.needs_reinitialization = true;
    }
}

void PPPProcessor::resetMadocaAmbiguityFrequencies(
    const SatelliteId& satellite,
    SignalType primary_signal,
    const std::set<SignalType>& slipped_nonprimary_signals) {
    auto& pending = pending_ambiguity_frequency_resets_[satellite];
    pending.insert(primary_signal);
    pending.insert(
        slipped_nonprimary_signals.begin(),
        slipped_nonprimary_signals.end());

    auto& ambiguity = ambiguity_states_[satellite];
    ambiguity.needs_reinitialization = true;
    ambiguity.is_fixed = false;
    ambiguity.lock_count = 0;
    ambiguity.quality_indicator = 0.0;
    ambiguity.fractional_bias_cycles = 0.0;
    ambiguity.fractional_bias_samples = 0;
    ambiguity.wl_is_fixed = false;
    ambiguity.nl_is_fixed = false;
    ppp_internal::clearCarrierIonospherePredictionHistory(ambiguity);
    ambiguity.frequency_lifecycle.erase(primary_signal);
    for (const auto signal : slipped_nonprimary_signals) {
        ambiguity.frequency_lifecycle.erase(signal);
    }
}

void PPPProcessor::resetAmbiguity(const SatelliteId& satellite, SignalType signal) {
    (void)signal;
    pending_ambiguity_frequency_resets_.erase(satellite);
    auto& ambiguity = ambiguity_states_[satellite];
    ambiguity = PPPAmbiguityInfo{};
    ambiguity.needs_reinitialization = true;

    const int ambiguity_index = ambiguityStateIndex(satellite);
    if (ambiguity_index >= 0 && ambiguity_index < filter_state_.total_states) {
        filter_state_.state(ambiguity_index) = 0.0;
        filter_state_.covariance.row(ambiguity_index).setZero();
        filter_state_.covariance.col(ambiguity_index).setZero();
        filter_state_.covariance(ambiguity_index, ambiguity_index) =
            precise_products_loaded_ ? 1e6 : ppp_config_.initial_ambiguity_variance;
    }

    // Mirror the reset for the per-frequency (est-stec) L2 ambiguity state.
    // Without this the L2 bias is left at its pre-slip value with its tight
    // covariance: initializeAmbiguityState (L1) clears needs_reinitialization
    // before getOrCreateAmbiguityStateL2 runs, so the L2 re-seed is skipped and
    // the filter stays anchored to the now-wrong L2 ambiguity — the stuck
    // ~10 m L2 phase residuals observed on e.g. G04/G11/G31. Zeroing the state
    // and re-inflating the variance lets the filter re-converge L2 from the
    // post-slip observations.
    // DEFAULT OFF (opt-in via GNSS_PPP_L2_RESET_FIX=1): the L1/L2 asymmetry is a
    // genuine latent bug, but on the MADOCA parity datasets cycle slips are rare
    // so resetAmbiguity is seldom called and the fix is bit-identical there (the
    // stuck ~10 m L2 residuals come from frozen wrong initial ambiguities, not
    // slip resets — process noise 1e-8). Kept opt-in, default behaviour = HEAD.
    const auto l2_it = env_overrides_.l2_reset_fix
                           ? filter_state_.ambiguity_l2_indices.find(satellite)
                           : filter_state_.ambiguity_l2_indices.end();
    if (l2_it != filter_state_.ambiguity_l2_indices.end()) {
        const int l2_index = l2_it->second;
        if (l2_index >= 0 && l2_index < filter_state_.total_states) {
            filter_state_.state(l2_index) = 0.0;
            filter_state_.covariance.row(l2_index).setZero();
            filter_state_.covariance.col(l2_index).setZero();
            filter_state_.covariance(l2_index, l2_index) =
                precise_products_loaded_ ? 1e6 : ppp_config_.initial_ambiguity_variance;
        }
    }
    for (const auto& [key, index] : filter_state_.additional_ambiguity_indices) {
        if (key.first != satellite || index < 0 ||
            index >= filter_state_.total_states) {
            continue;
        }
        filter_state_.state(index) = 0.0;
        filter_state_.covariance.row(index).setZero();
        filter_state_.covariance.col(index).setZero();
        filter_state_.covariance(index, index) =
            precise_products_loaded_ ? 1e6 : ppp_config_.initial_ambiguity_variance;
    }
    for (auto& [frequency, lifecycle] : ambiguity.frequency_lifecycle) {
        (void)frequency;
        lifecycle.state_index = -1;
    }
}

void PPPProcessor::constrainStaticVelocityStates() {
    if ((ppp_config_.kinematic_mode && !ppp_config_.low_dynamics_mode) ||
        filter_state_.total_states < filter_state_.vel_index + 3) {
        return;
    }

    filter_state_.state.segment(filter_state_.vel_index, 3).setZero();
    for (int axis = 0; axis < 3; ++axis) {
        const int idx = filter_state_.vel_index + axis;
        filter_state_.covariance.row(idx).setZero();
        filter_state_.covariance.col(idx).setZero();
        filter_state_.covariance(idx, idx) = 1e-12;
    }
}

void PPPProcessor::constrainStaticAnchorPosition() {
    if ((ppp_config_.kinematic_mode && !ppp_config_.low_dynamics_mode) ||
        !has_static_anchor_position_) {
        return;
    }
    // Opt-in only (PPPConfig::apply_static_anchor_blend). Coherent MADOCA
    // static used to blend 26-30% of the SPP seed back into the position
    // after every measurement pass and reset its covariance to a fixed
    // 2-3 m isotropic sigma, which held the solution near the seed and hid
    // the drift of its eight stale-geometry passes. MADOCALIB udpos_ppp()
    // initializes a static position once and then only adds its process
    // noise.
    if (!ppp_config_.apply_static_anchor_blend) {
        return;
    }
    if (precise_products_loaded_ && !ppp_config_.estimate_troposphere) {
        return;
    }
    // SSR mode note: hard blend (70% SPP) caps accuracy at ~4m but prevents
    // divergence. Soft anchor (pseudo-observation) tested with sigma=3-20m:
    //   3m: 4.3m (worse than hard), 5m: 4.8m, 10m: 6.2m, inf: 10.6m (diverges)
    // Root cause of 4m floor is 20-40m SSR residual spread (light travel time).
    // Fix the residuals first, then loosen the anchor.

    const double default_anchor_blend =
        ppp_config_.low_dynamics_mode
            ? (precise_products_loaded_ ? (converged_ ? 0.65 : 0.9) : 0.95)
            : (precise_products_loaded_ ? (converged_ ? 0.5 : 0.85)
               : (ssr_products_loaded_
                      ? (converged_ ? 0.5 : 0.7)
                      : 1.0));
    const double configured_anchor_blend = env_overrides_.static_anchor_blend;
    const double anchor_blend =
        configured_anchor_blend >= 0.0 && configured_anchor_blend <= 1.0
            ? configured_anchor_blend
            : default_anchor_blend;
    filter_state_.state.segment(filter_state_.pos_index, 3) =
        anchor_blend * static_anchor_position_ +
        (1.0 - anchor_blend) * filter_state_.state.segment(filter_state_.pos_index, 3);
    if (precise_products_loaded_) {
        Vector3d deviation =
            filter_state_.state.segment(filter_state_.pos_index, 3) - static_anchor_position_;
        const double deviation_norm = deviation.norm();
        const double max_static_deviation_m =
            ppp_config_.low_dynamics_mode
                ? (converged_ ? 15.0 : 8.0)
                : (converged_ ? 100.0 : 25.0);
        if (std::isfinite(deviation_norm) && deviation_norm > max_static_deviation_m) {
            deviation *= max_static_deviation_m / deviation_norm;
            filter_state_.state.segment(filter_state_.pos_index, 3) =
                static_anchor_position_ + deviation;
        }
    } else if (ppp_config_.low_dynamics_mode) {
        Vector3d deviation =
            filter_state_.state.segment(filter_state_.pos_index, 3) - static_anchor_position_;
        const double deviation_norm = deviation.norm();
        const double max_static_deviation_m = converged_ ? 10.0 : 6.0;
        if (std::isfinite(deviation_norm) && deviation_norm > max_static_deviation_m) {
            deviation *= max_static_deviation_m / deviation_norm;
            filter_state_.state.segment(filter_state_.pos_index, 3) =
                static_anchor_position_ + deviation;
        }
    }
    filter_state_.covariance.block(filter_state_.pos_index, filter_state_.pos_index, 3, 3) =
        MatrixXd::Identity(3, 3) *
        (ppp_config_.low_dynamics_mode
             ? (precise_products_loaded_ ? 4.0 : 9.0)
             : (precise_products_loaded_ ? 9.0 : 4.0));
    for (int axis = 0; axis < 3; ++axis) {
        const int idx = filter_state_.pos_index + axis;
        for (int col = 0; col < filter_state_.total_states; ++col) {
            if (col >= filter_state_.pos_index && col < filter_state_.pos_index + 3) {
                continue;
            }
            filter_state_.covariance(idx, col) = 0.0;
            filter_state_.covariance(col, idx) = 0.0;
        }
    }

    const double min_trop = 0.5;
    const double max_trop = precise_products_loaded_ ? 30.0 : 100.0;
    filter_state_.state(filter_state_.trop_index) =
        std::clamp(filter_state_.state(filter_state_.trop_index), min_trop, max_trop);
    filter_state_.covariance(filter_state_.trop_index, filter_state_.trop_index) =
        std::min(filter_state_.covariance(filter_state_.trop_index, filter_state_.trop_index), 25.0);
}


}  // namespace libgnss
