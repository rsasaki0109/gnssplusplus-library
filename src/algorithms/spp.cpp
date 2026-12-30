#include <libgnss++/algorithms/spp.hpp>
#include <libgnss++/algorithms/galileo_group_delay.hpp>
#include <libgnss++/algorithms/ppp_utils.hpp>
#include <libgnss++/algorithms/spp_velocity.hpp>
#include <libgnss++/core/constants.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/signal_policy.hpp>
#include <libgnss++/core/signals.hpp>
#include <libgnss++/models/troposphere.hpp>
#include <libgnss++/models/ionosphere.hpp>
#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <utility>

#include "correction_products_internal.hpp"

namespace libgnss {

namespace {

using correction_products_internal::biasObservationCode;
using correction_products_internal::ionexPiercePointAndMapping;

constexpr double kDegreesToRadians = M_PI / 180.0;

double mrtklibBroadcastVarianceM2(GNSSSystem system, double accuracy_m) {
    if (system == GNSSSystem::Galileo) {
        int sisa = 255;
        if (accuracy_m >= 0.0 && accuracy_m <= 0.5) {
            sisa = static_cast<int>(accuracy_m / 0.01);
        } else if (accuracy_m <= 1.0) {
            sisa = static_cast<int>((accuracy_m - 0.5) / 0.02) + 50;
        } else if (accuracy_m <= 2.0) {
            sisa = static_cast<int>((accuracy_m - 1.0) / 0.04) + 75;
        } else if (accuracy_m <= 6.0) {
            // Preserve MRTKLIB sisa_index()'s integer cast before division.
            sisa = static_cast<int>(accuracy_m - 2.0) / 0.16 + 100;
        }
        double sigma_m = 500.0;
        if (sisa <= 49) sigma_m = sisa * 0.01;
        else if (sisa <= 74) sigma_m = 0.5 + (sisa - 50) * 0.02;
        else if (sisa <= 99) sigma_m = 1.0 + (sisa - 75) * 0.04;
        else if (sisa <= 125) sigma_m = 2.0 + (sisa - 100) * 0.16;
        return sigma_m * sigma_m;
    }
    constexpr double kUraThresholdM[] = {
        2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0,
        96.0, 192.0, 384.0, 768.0, 1536.0, 3072.0, 6144.0};
    int index = 0;
    while (index < 15 && kUraThresholdM[index] < accuracy_m) ++index;
    const double sigma_m = index < 15 ? kUraThresholdM[index] : 6144.0;
    return sigma_m * sigma_m;
}

bool isSPPSystemEnabled(GNSSSystem system, const SPPProcessor::SPPConfig& config) {
    switch (system) {
        case GNSSSystem::GPS:
        case GNSSSystem::Galileo:
        case GNSSSystem::QZSS:
            return true;
        case GNSSSystem::GLONASS:
            return config.enable_glonass;
        case GNSSSystem::BeiDou:
            return config.enable_beidou;
        default:
            return false;
    }
}

bool isPrimarySPPSignal(const Observation& observation,
                        const SPPProcessor::SPPConfig& config) {
    return isSPPSystemEnabled(observation.satellite.system, config) &&
           signal_policy::isPrimarySignal(observation.satellite.system, observation.signal);
}

bool isCandidateSPPSignal(const Observation& observation,
                          const SPPProcessor::SPPConfig& config) {
    if (!isSPPSystemEnabled(observation.satellite.system, config)) {
        return false;
    }
    if (signal_policy::isPrimarySignal(observation.satellite.system, observation.signal)) {
        return true;
    }
    return config.use_ionosphere_free_combination &&
           signal_policy::isSecondarySignal(observation.satellite.system, observation.signal);
}

const Observation* selectBestObservation(const std::vector<Observation>& observations,
                                         bool primary) {
    const Observation* best = nullptr;
    int best_priority = 1000;
    double best_snr = -std::numeric_limits<double>::infinity();
    for (const auto& observation : observations) {
        const GNSSSystem system = observation.satellite.system;
        const bool matches =
            primary ? signal_policy::isPrimarySignal(system, observation.signal)
                    : signal_policy::isSecondarySignal(system, observation.signal);
        if (!matches) {
            continue;
        }
        const int priority = signal_policy::signalPriority(system, observation.signal, primary);
        const double snr = std::isfinite(observation.snr) ? observation.snr : 0.0;
        if (!best || priority < best_priority ||
            (priority == best_priority && snr > best_snr)) {
            best = &observation;
            best_priority = priority;
            best_snr = snr;
        }
    }
    return best;
}

double combinedSnr(double primary_snr, double secondary_snr) {
    const bool primary_valid = std::isfinite(primary_snr) && primary_snr > 0.0;
    const bool secondary_valid = std::isfinite(secondary_snr) && secondary_snr > 0.0;
    if (primary_valid && secondary_valid) {
        return std::min(primary_snr, secondary_snr);
    }
    if (primary_valid) {
        return primary_snr;
    }
    return secondary_valid ? secondary_snr : 0.0;
}

GNSSSystem clockBiasGroup(GNSSSystem system) {
    switch (system) {
        case GNSSSystem::GPS:
        case GNSSSystem::QZSS:
            return GNSSSystem::GPS;
        case GNSSSystem::Galileo:
        case GNSSSystem::BeiDou:
        case GNSSSystem::GLONASS:
        case GNSSSystem::NavIC:
            return system;
        default:
            return GNSSSystem::UNKNOWN;
    }
}

bool usesSeparateClockBias(GNSSSystem group) {
    return group != GNSSSystem::UNKNOWN && group != GNSSSystem::GPS;
}

GNSSSystem selectReferenceClockGroup(const std::map<GNSSSystem, int>& group_counts) {
    const auto gps_it = group_counts.find(GNSSSystem::GPS);
    if (gps_it != group_counts.end() && gps_it->second > 0) {
        return GNSSSystem::GPS;
    }

    GNSSSystem best_group = GNSSSystem::UNKNOWN;
    int best_count = -1;
    for (const auto& [group, count] : group_counts) {
        if (count > best_count) {
            best_group = group;
            best_count = count;
        }
    }
    return best_group;
}

void initializePreprocessDiagnostics(const ObservationData& obs,
                                     SPPProcessor::PreprocessDiagnostics* diagnostics) {
    if (diagnostics == nullptr) {
        return;
    }
    diagnostics->available = true;
    diagnostics->ionosphere_free_rows_expanded = false;
    diagnostics->input_rows = obs.observations.size();
    diagnostics->accepted_rows = 0;
    diagnostics->rejected_rows = 0;
    diagnostics->rows.clear();
    diagnostics->rows.reserve(obs.observations.size());
    diagnostics->reason_counts.clear();
    for (std::size_t i = 0; i < obs.observations.size(); ++i) {
        SPPProcessor::PreprocessRowDiagnostic row;
        row.input_row_index = i;
        row.system = obs.observations[i].satellite.system;
        diagnostics->rows.push_back(std::move(row));
    }
}

void markPreprocessRow(SPPProcessor::PreprocessDiagnostics* diagnostics,
                       std::size_t input_row_index,
                       bool accepted,
                       const char* reason) {
    if (diagnostics == nullptr || input_row_index >= diagnostics->rows.size()) {
        return;
    }
    auto& row = diagnostics->rows[input_row_index];
    if (row.terminal) {
        return;
    }
    row.accepted = accepted;
    row.terminal = true;
    row.reason = reason != nullptr ? reason : "unknown";
}

void finalizePreprocessDiagnostics(
    SPPProcessor::PreprocessDiagnostics* diagnostics) {
    if (diagnostics == nullptr) {
        return;
    }
    diagnostics->accepted_rows = 0;
    diagnostics->rejected_rows = 0;
    diagnostics->reason_counts.clear();
    for (auto& row : diagnostics->rows) {
        if (!row.terminal) {
            row.accepted = false;
            row.terminal = true;
            row.reason = "not-used-by-spp-preprocess";
        }
        if (row.accepted) {
            ++diagnostics->accepted_rows;
        } else {
            ++diagnostics->rejected_rows;
        }
        ++diagnostics->reason_counts[row.reason];
    }
}

double groupDelayCorrectionMeters(
    const Observation& observation,
    const Ephemeris& eph,
    bool use_signal_specific_galileo_group_delay) {
    if (observation.satellite.system == GNSSSystem::Galileo) {
        return galileo_group_delay::correctionMeters(
            observation, eph, use_signal_specific_galileo_group_delay);
    }
    switch (observation.satellite.system) {
        case GNSSSystem::GPS:
        case GNSSSystem::QZSS:
            return eph.tgd * constants::SPEED_OF_LIGHT;
        case GNSSSystem::BeiDou:
            switch (observation.signal) {
                case SignalType::BDS_B1I:
                case SignalType::BDS_B1C:
                    return eph.tgd * constants::SPEED_OF_LIGHT;
                case SignalType::BDS_B2I:
                case SignalType::BDS_B2A:
                    return eph.tgd_secondary * constants::SPEED_OF_LIGHT;
                case SignalType::BDS_B3I:
                default:
                    return 0.0;
            }
        default:
            return 0.0;
    }
}

// IS-GPS-200 defines the L2 (and, by the same relation, L5) group delay as
// gamma_1k * TGD with gamma_1k = (f1/fk)^2.  A code IFLC row therefore carries
// (c1 + c2 * gamma_1k) * c * TGD, which is zero for any pair because
// c1 + c2 * gamma_1k = 0 (the combination removes every 1/f^2 term).  Summing
// the unscaled TGD on both legs would leave c * TGD behind.  This applies to
// the native GPS/QZSS IFLC rows only: the literal MRTKLIB IFLC path and the
// "no explicit code bias" path keep their own handling.
bool iflcGroupDelayUsesGamma(const SPPProcessor::SPPConfig& config,
                             GNSSSystem system) {
    return config.use_ionosphere_free_combination &&
           !config.mrtklib_iflc_code_bias &&
           !config.use_official_no_explicit_code_bias &&
           (system == GNSSSystem::GPS || system == GNSSSystem::QZSS);
}

double gpsQzssIflcGroupDelayMeters(const Ephemeris& eph,
                                   SignalType primary_signal,
                                   SignalType secondary_signal,
                                   double primary_coeff,
                                   double secondary_coeff,
                                   double fallback_meters) {
    const double f1 = signalFrequencyHz(primary_signal, &eph);
    const double f2 = signalFrequencyHz(secondary_signal, &eph);
    if (!(f1 > 0.0) || !(f2 > 0.0)) {
        return fallback_meters;
    }
    const double gamma = (f1 / f2) * (f1 / f2);
    return (primary_coeff + secondary_coeff * gamma) * eph.tgd *
           constants::SPEED_OF_LIGHT;
}

double dcbEntryBiasMeters(const DCBEntry& entry) {
    std::string unit = entry.unit;
    std::transform(unit.begin(), unit.end(), unit.begin(), [](unsigned char ch) {
        return static_cast<char>(std::toupper(ch));
    });
    if (unit == "NS") {
        return entry.bias * constants::SPEED_OF_LIGHT * 1e-9;
    }
    if (unit == "M" || unit == "METER" || unit == "METERS") {
        return entry.bias;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

bool findOsbBiasMeters(const DCBProducts& dcb_products,
                       const SatelliteId& satellite,
                       const std::string& observation_code,
                       const GNSSTime& time,
                       double& bias_m) {
    const DCBEntry* entry =
        dcb_products.findObservableBias(satellite, observation_code, time);
    if (entry == nullptr) {
        return false;
    }
    const double converted = dcbEntryBiasMeters(*entry);
    if (!std::isfinite(converted)) {
        return false;
    }
    bias_m = converted;
    return true;
}

double observationDcbBiasMeters(const DCBProducts& dcb_products,
                                const GNSSTime& time,
                                const SatelliteId& satellite,
                                SignalType primary_signal,
                                SignalType secondary_signal,
                                bool use_ionosphere_free,
                                double coeff_primary,
                                double coeff_secondary) {
    const std::string primary_code = biasObservationCode(primary_signal);
    if (primary_code.empty()) {
        return 0.0;
    }

    double primary_bias_m = 0.0;
    const bool have_primary =
        findOsbBiasMeters(dcb_products, satellite, primary_code, time, primary_bias_m);
    if (!use_ionosphere_free || secondary_signal == SignalType::SIGNAL_TYPE_COUNT) {
        return have_primary ? primary_bias_m : 0.0;
    }

    const std::string secondary_code = biasObservationCode(secondary_signal);
    if (secondary_code.empty()) {
        return have_primary ? coeff_primary * primary_bias_m : 0.0;
    }

    double secondary_bias_m = 0.0;
    const bool have_secondary =
        findOsbBiasMeters(dcb_products, satellite, secondary_code, time, secondary_bias_m);
    if (!have_primary && !have_secondary) {
        return 0.0;
    }
    return coeff_primary * (have_primary ? primary_bias_m : 0.0) +
           coeff_secondary * (have_secondary ? secondary_bias_m : 0.0);
}

double ssrBiasLookup(const std::map<uint8_t, double>& code_bias_m,
                     GNSSSystem system,
                     uint8_t signal_id) {
    const auto it = code_bias_m.find(signal_id);
    if (it != code_bias_m.end()) {
        return it->second;
    }
    if (system == GNSSSystem::GPS && (signal_id == 8U || signal_id == 9U)) {
        const auto sibling = code_bias_m.find(signal_id == 8U ? 9U : 8U);
        if (sibling != code_bias_m.end()) {
            return sibling->second;
        }
    }
    return 0.0;
}

double observationSsrCodeBiasMeters(GNSSSystem system,
                                    SignalType primary_signal,
                                    SignalType secondary_signal,
                                    bool use_ionosphere_free,
                                    double coeff_primary,
                                    double coeff_secondary,
                                    const std::map<uint8_t, double>& code_bias_m) {
    const uint8_t primary_id = rtcmSsrSignalId(system, primary_signal);
    if (primary_id == 0U) {
        return 0.0;
    }

    const double primary_bias_m = ssrBiasLookup(code_bias_m, system, primary_id);
    if (!use_ionosphere_free || secondary_signal == SignalType::SIGNAL_TYPE_COUNT) {
        return primary_bias_m;
    }

    const uint8_t secondary_id = rtcmSsrSignalId(system, secondary_signal);
    if (secondary_id == 0U) {
        return coeff_primary * primary_bias_m;
    }
    const double secondary_bias_m = ssrBiasLookup(code_bias_m, system, secondary_id);
    return coeff_primary * primary_bias_m + coeff_secondary * secondary_bias_m;
}

double ionosphereDelayMetersFromTecu(SignalType signal,
                                     const Ephemeris* eph,
                                     double stec_tecu) {
    const double frequency_hz = signalFrequencyHz(signal, eph);
    if (frequency_hz <= 0.0 || !std::isfinite(stec_tecu)) {
        return 0.0;
    }
    return 40.3e16 * stec_tecu / (frequency_hz * frequency_hz);
}

double elevationMaskRadians(double configured_mask) {
    if (!std::isfinite(configured_mask)) {
        return 0.0;
    }
    // Phase43 uses an explicit -90 degree mask for raw/nav reconnaissance so
    // below-horizon rows can recover an SPP anchor.  Other non-positive masks
    // retain the historical no-mask meaning.
    if (configured_mask <= -90.0) {
        return -M_PI / 2.0;
    }
    if (configured_mask <= 0.0) return 0.0;
    // ProcessorConfig documents degrees, but some older examples passed
    // radians. Accept both to avoid surprising existing callers.
    return configured_mask > M_PI / 2.0 ? configured_mask * M_PI / 180.0 : configured_mask;
}

double median(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const size_t mid = values.size() / 2U;
    if (values.size() % 2U == 1U) {
        return values[mid];
    }
    return 0.5 * (values[mid - 1U] + values[mid]);
}

double residualRms(const VectorXd& residuals) {
    if (residuals.size() == 0) {
        return 0.0;
    }

    double sum_sq = 0.0;
    int count = 0;
    for (int i = 0; i < residuals.size(); ++i) {
        if (!std::isfinite(residuals(i))) {
            continue;
        }
        sum_sq += residuals(i) * residuals(i);
        ++count;
    }
    return count > 0 ? std::sqrt(sum_sq / static_cast<double>(count)) : 0.0;
}

double maxAbsResidual(const VectorXd& residuals) {
    double max_abs = 0.0;
    for (int i = 0; i < residuals.size(); ++i) {
        if (std::isfinite(residuals(i))) {
            max_abs = std::max(max_abs, std::abs(residuals(i)));
        }
    }
    return max_abs;
}

double robustHuberWeightFactor(double residual_m,
                               double sigma_m,
                               double threshold_sigma,
                               double min_factor) {
    if (!std::isfinite(residual_m) ||
        !std::isfinite(sigma_m) ||
        sigma_m <= 0.0 ||
        !std::isfinite(threshold_sigma) ||
        threshold_sigma <= 0.0) {
        return 1.0;
    }
    const double normalized_residual = std::abs(residual_m) / sigma_m;
    if (normalized_residual <= threshold_sigma) {
        return 1.0;
    }
    const double bounded_min =
        std::clamp(std::isfinite(min_factor) ? min_factor : 0.0, 0.0, 1.0);
    return std::clamp(threshold_sigma / normalized_residual, bounded_min, 1.0);
}

// A valid SPP geometry covariance is normally obtained from the weighted
// pseudorange normal matrix.  This fallback is deliberately conservative for
// a rank-deficient or numerically unusable geometry; callers must never see
// an uninitialized Eigen matrix in a PositionSolution.
constexpr double kSppFallbackPositionSigmaM = 100.0;

}  // namespace

SPPProcessor::SPPProcessor() {
    // Initialize with default configuration
    estimated_position_.setZero();
    receiver_clock_bias_ = 0.0;
}

SPPProcessor::SPPProcessor(const SPPConfig& spp_config) : spp_config_(spp_config) {
    ssr_products_.setCausal(spp_config_.causal);
    estimated_position_.setZero();
    receiver_clock_bias_ = 0.0;
}

bool SPPProcessor::initialize(const ProcessorConfig& config) {
    config_ = config;
    reset();
    return true;
}

PositionSolution SPPProcessor::processEpoch(
    const ObservationData& obs,
    const NavigationData& nav) {
    auto start_time = std::chrono::high_resolution_clock::now();

    PositionSolution solution;
    solution.time = obs.time;
    solution.status = SolutionStatus::NONE;
    last_applied_precise_orbit_clock_measurements_ = 0;
    last_applied_ssr_orbit_clock_corrections_ = 0;
    last_applied_ssr_code_bias_corrections_ = 0;
    last_applied_ionex_corrections_ = 0;
    last_applied_dcb_corrections_ = 0;
    last_applied_ssr_orbit_m_ = 0.0;
    last_applied_ssr_clock_m_ = 0.0;
    last_applied_ssr_code_bias_m_ = 0.0;
    last_applied_ionex_m_ = 0.0;
    last_applied_dcb_m_ = 0.0;

    try {
        // Use RINEX header position for initialization if available
        if ((estimated_position_.norm() < 1000.0 || position_is_cold_start_seed_) &&
            obs.receiver_position.norm() > 1e6) {
            estimated_position_ = obs.receiver_position;
            position_is_cold_start_seed_ = false;
        }

        // Validate and filter observations
        auto valid_obs = validateObservations(obs, nav, obs.time);
        if (valid_obs.size() < 4) {
            updateStatistics(0.0, false);
            return solution;
        }

        // Solve position using native least-squares solver
        solution = solvePosition(valid_obs, nav, obs.time);
        if (solution.isValid()) {
            const double dt = has_last_valid_position_ ? solution.time - last_valid_time_ : 0.0;
            if (spp_config_.enable_position_jump_gate &&
                has_last_valid_position_ &&
                dt > 0.0 &&
                std::isfinite(dt) &&
                spp_config_.max_position_jump_rate_mps > 0.0) {
                const double jump_m = (solution.position_ecef - last_valid_position_).norm();
                const double jump_rate_mps = jump_m / dt;
                const double allowed_jump_m =
                    std::max(spp_config_.max_position_jump_min_m,
                             spp_config_.max_position_jump_rate_mps * dt);
                solution.spp_position_jump_m = jump_m;
                solution.spp_position_jump_rate_mps = jump_rate_mps;
                if (std::isfinite(jump_m) &&
                    std::isfinite(allowed_jump_m) &&
                    allowed_jump_m > 0.0 &&
                    jump_m > allowed_jump_m) {
                    solution.spp_position_jump_gate_rejections = 1;
                    solution.status = SolutionStatus::NONE;
                    estimated_position_ = last_valid_position_;
                    receiver_clock_bias_ = last_valid_clock_bias_;
                }
            }
            if (solution.isValid()) {
                has_last_valid_position_ = true;
                last_valid_position_ = solution.position_ecef;
                last_valid_time_ = solution.time;
                last_valid_clock_bias_ = solution.receiver_clock_bias;
            }
        }
        last_applied_precise_orbit_clock_measurements_ =
            solution.spp_precise_orbit_clock_measurements;
        last_applied_ssr_orbit_clock_corrections_ =
            solution.spp_ssr_orbit_clock_corrections;
        last_applied_ssr_code_bias_corrections_ =
            solution.spp_ssr_code_bias_corrections;
        last_applied_ionex_corrections_ = solution.spp_ionex_corrections;
        last_applied_dcb_corrections_ = solution.spp_dcb_corrections;
        last_applied_ssr_orbit_m_ = solution.spp_ssr_orbit_meters;
        last_applied_ssr_clock_m_ = solution.spp_ssr_clock_meters;
        last_applied_ssr_code_bias_m_ = solution.spp_ssr_code_bias_meters;
        last_applied_ionex_m_ = solution.spp_ionex_meters;
        last_applied_dcb_m_ = solution.spp_dcb_meters;

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        solution.processing_time_ms = duration.count();

        updateStatistics(duration.count(), solution.isValid());

    } catch (const std::exception&) {
        updateStatistics(0.0, false);
    }

    return solution;
}

ProcessorStats SPPProcessor::getStats() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ProcessorStats stats;
    stats.total_epochs = total_epochs_processed_;
    stats.valid_solutions = successful_solutions_;
    if (total_epochs_processed_ > 0) {
        stats.average_processing_time_ms = total_processing_time_ms_ / total_epochs_processed_;
    }
    return stats;
}

void SPPProcessor::reset() {
    estimated_position_.setZero();
    position_is_cold_start_seed_ = false;
    receiver_clock_bias_ = 0.0;
    system_biases_.clear();
    has_last_valid_position_ = false;
    last_valid_position_.setZero();
    last_valid_time_ = GNSSTime();
    last_valid_clock_bias_ = 0.0;
    baro_filter_.reset();
    baro_samples_.clear();
    last_baro_diagnostics_ = BaroEpochDiagnostics{};
    baro_prior_active_ = false;
    last_applied_precise_orbit_clock_measurements_ = 0;
    last_applied_ssr_orbit_clock_corrections_ = 0;
    last_applied_ssr_code_bias_corrections_ = 0;
    last_applied_ionex_corrections_ = 0;
    last_applied_dcb_corrections_ = 0;
    last_applied_ssr_orbit_m_ = 0.0;
    last_applied_ssr_clock_m_ = 0.0;
    last_applied_ssr_code_bias_m_ = 0.0;
    last_applied_ionex_m_ = 0.0;
    last_applied_dcb_m_ = 0.0;

    std::lock_guard<std::mutex> lock(stats_mutex_);
    total_epochs_processed_ = 0;
    successful_solutions_ = 0;
    total_processing_time_ms_ = 0.0;
}

bool SPPProcessor::loadPreciseProducts(const std::string& orbit_file,
                                       const std::string& clock_file) {
    precise_products_.clear();

    bool loaded_any = false;
    if (!orbit_file.empty()) {
        loaded_any = precise_products_.loadSP3File(orbit_file) || loaded_any;
    }
    if (!clock_file.empty()) {
        loaded_any = precise_products_.loadClockFile(clock_file) || loaded_any;
    }
    precise_products_loaded_ = loaded_any;
    return precise_products_loaded_;
}

bool SPPProcessor::loadSSRProducts(const std::string& ssr_file) {
    ssr_products_.clear();
    if (ssr_file.empty()) {
        ssr_products_loaded_ = false;
        return false;
    }
    ssr_products_loaded_ = ssr_products_.loadCSVFile(ssr_file);
    return ssr_products_loaded_;
}

bool SPPProcessor::loadIONEXProducts(const std::string& ionex_file) {
    ionex_products_.clear();
    if (ionex_file.empty()) {
        ionex_products_loaded_ = false;
        return false;
    }
    ionex_products_loaded_ = ionex_products_.loadIONEXFile(ionex_file);
    return ionex_products_loaded_;
}

bool SPPProcessor::loadDCBProducts(const std::string& dcb_file) {
    dcb_products_.clear();
    if (dcb_file.empty()) {
        dcb_products_loaded_ = false;
        return false;
    }
    dcb_products_loaded_ = dcb_products_.loadFile(dcb_file);
    return dcb_products_loaded_;
}

PositionSolution SPPProcessor::solvePosition(const std::vector<SPPObservation>& valid_obs,
                                           const NavigationData& nav,
                                           const GNSSTime& time) {
    if (spp_config_.baro.enabled) {
        return solvePositionBaroAided(valid_obs, nav, time);
    }
    // Direct call to native least-squares solver
    return solvePositionLS(valid_obs, nav, time);
}

PositionSolution SPPProcessor::solvePositionBaroAided(
    const std::vector<SPPObservation>& valid_obs,
    const NavigationData& nav,
    const GNSSTime& time) {
    const auto& cfg = spp_config_.baro;
    last_baro_diagnostics_ = BaroEpochDiagnostics{};
    auto& diag = last_baro_diagnostics_;
    baro_filter_.setConfig(cfg);

    // 1. Unconstrained solve: exactly the barometer-OFF measurement path.  Its
    //    height is the only GNSS information the filter ever sees, so the
    //    height constraint below can never feed back into its own input.
    PositionSolution base = solvePositionLS(valid_obs, nav, time);

    double baro_height_m = 0.0;
    diag.baro_available = baro_samples_.heightAt(
        time, cfg.sample_window_s, cfg.max_sample_age_s, baro_height_m, &diag.sample_count);
    diag.filter_initialized = baro_filter_.initialized();
    diag.baro_height_m = baro_height_m;
    if (!diag.baro_available) {
        diag.final_height_m = base.isValid() ? base.position_geodetic.height : 0.0;
        return base;
    }

    // 2. Unconstrained height, its inflated sigma and the geometry gate.
    double base_height_m = 0.0;
    double base_sigma_m = 0.0;
    if (base.isValid()) {
        double lat = 0.0, lon = 0.0, h = 0.0;
        ecef2geodetic(base.position_ecef, lat, lon, h);
        const Vector3d up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon),
                          std::sin(lat));
        const double var_up = up.dot(base.position_covariance * up);
        base_height_m = h;
        base_sigma_m = std::max(
            cfg.gnss_sigma_floor_m,
            cfg.gnss_sigma_scale * std::sqrt(std::max(0.0, var_up)));
        diag.unconstrained_height_m = h;
        diag.unconstrained_sigma_m = base_sigma_m;
        diag.geometry_good = std::isfinite(base_sigma_m) &&
                             base.num_satellites >= cfg.init_min_satellites &&
                             std::isfinite(base.gdop) && base.gdop <= cfg.init_max_gdop;
        diag.final_height_m = h;
    }

    // 3. Causal KF: initialise from a good GNSS height, then predict + baro.
    if (!baro_filter_.initialized()) {
        if (diag.geometry_good) {
            baro_filter_.initialize(time, base_height_m, base_sigma_m, baro_height_m);
            diag.initialized_this_epoch = true;
            diag.filter_initialized = true;
            diag.bias_m = baro_filter_.bias();
            diag.bias_sigma_m = baro_filter_.biasSigma();
        }
        return base;
    }
    diag.filter_initialized = true;
    baro_filter_.predict(time);
    diag.baro_update_accepted = baro_filter_.updateBaro(baro_height_m);
    diag.rebase_count = baro_filter_.rebaseCount();
    diag.prior_height_m = baro_filter_.height();
    diag.prior_sigma_m = std::max(cfg.prior_sigma_floor_m, baro_filter_.heightSigma());

    // 4. GNSS height update (after the prior was captured, so the constraint
    //    in step 5 does not contain this epoch's own GNSS height).
    if (diag.geometry_good) {
        diag.gnss_update_accepted = baro_filter_.updateGnss(base_height_m, base_sigma_m);
    }
    diag.bias_m = baro_filter_.bias();
    diag.bias_sigma_m = baro_filter_.biasSigma();

    if (!base.isValid() || !(diag.prior_sigma_m <= cfg.max_prior_sigma_m)) {
        return base;
    }

    // 5. Constrained re-solve with the prior height as an extra LS row.
    const Vector3d saved_position = estimated_position_;
    const double saved_clock_bias = receiver_clock_bias_;
    const auto saved_system_biases = system_biases_;
    const bool saved_cold_start_seed = position_is_cold_start_seed_;
    baro_prior_active_ = true;
    baro_prior_height_m_ = diag.prior_height_m;
    baro_prior_sigma_m_ = diag.prior_sigma_m;
    PositionSolution constrained = solvePositionLS(valid_obs, nav, time);
    baro_prior_active_ = false;
    if (constrained.isValid()) {
        diag.constraint_applied = true;
        diag.final_height_m = constrained.position_geodetic.height;
        return constrained;
    }
    estimated_position_ = saved_position;
    receiver_clock_bias_ = saved_clock_bias;
    system_biases_ = saved_system_biases;
    position_is_cold_start_seed_ = saved_cold_start_seed;
    return base;
}

PositionSolution SPPProcessor::solvePositionLS(const std::vector<SPPObservation>& valid_obs,
                                               const NavigationData& nav,
                                               const GNSSTime& time,
                                               bool allow_qc_rejection) {
    PositionSolution solution;
    solution.time = time;
    solution.status = SolutionStatus::SPP;

    // Cold start: no receiver position is known yet (no RINEX header seed and
    // no previous solution).  initializePosition() only provides a crude
    // linearization point (0.9 * first satellite position), from which the
    // elevation of every satellite is meaningless: only 2-3 satellites used to
    // pass the mask there, the epoch failed, and the same bogus seed was kept
    // for every later epoch (permanent lockout).  RTKLIB rescode() treats an
    // unset receiver position as el = pi/2 for every satellite, i.e. the
    // elevation mask is bypassed until the estimate has moved to a plausible
    // location.  Mirror that: while a cold start is still unsettled (Newton
    // step larger than kColdStartSettledStepM) the mask is not applied; it is
    // applied from the following iteration on and always to the final
    // measurement set.
    constexpr double kColdStartSettledStepM = 1000.0;
    //
    // The seed is remembered in position_is_cold_start_seed_ until a solve
    // stores a position, so a failed cold-start epoch does not make the next
    // epoch re-use the same bogus linearization point.
    const bool cold_start =
        estimated_position_.norm() < 1000.0 || position_is_cold_start_seed_;
    if (cold_start) {
        position_is_cold_start_seed_ =
            initializePosition(valid_obs, nav, time);
    }

    struct MeasurementModel {
        SPPObservation spp_observation;
        Vector3d satellite_position;
        Vector3d satellite_velocity = Vector3d::Zero();       ///< For Doppler velocity LS (spp_velocity.hpp)
        double satellite_clock_drift = 0.0;                   ///< s/s, for Doppler velocity LS
        double doppler_hz = 0.0;                               ///< For Doppler velocity LS
        double signal_frequency_hz = 0.0;                      ///< For Doppler velocity LS
        bool has_doppler = false;                              ///< For Doppler velocity LS
        GNSSSystem clock_group = GNSSSystem::UNKNOWN;
        double corrected_pseudorange = 0.0;
        double elevation = 0.0;
        double variance = 1.0;
        double weight = 1.0;
        double ionex_correction_m = 0.0;
        double ssr_orbit_correction_m = 0.0;
        double ssr_clock_correction_m = 0.0;
        double ssr_code_bias_m = 0.0;
        double dcb_correction_m = 0.0;
        bool precise_orbit_clock = false;
        bool ssr_orbit_clock_applied = false;
        bool ssr_code_bias_applied = false;
        bool ionex_applied = false;
        bool dcb_applied = false;
    };

    // Broadcast state and ephemeris selection depend on the observation and
    // epoch, but not on the receiver position, in the ordinary SPP path.
    // Reusing them across the three/four position iterations avoids repeated
    // navigation-map lookups while preserving the exact first-iteration
    // calculation order.  Precise products, SSR orbit corrections, and the
    // literal MRTKLIB path all have position/selection-dependent branches and
    // deliberately stay on the uncached path.
    struct BroadcastMeasurementCache {
        bool state_attempted = false;
        bool state_valid = false;
        Vector3d satellite_position = Vector3d::Zero();
        Vector3d satellite_velocity = Vector3d::Zero();
        double satellite_clock_bias = 0.0;
        double satellite_clock_drift = 0.0;
        GNSSTime corrected_transmit_time;
        bool ephemeris_lookup_attempted = false;
        const Ephemeris* ephemeris = nullptr;
    };

    const bool cache_broadcast_measurements =
        !spp_config_.mrtklib_iflc_code_bias &&
        !(spp_config_.use_precise_products && precise_products_loaded_) &&
        !(spp_config_.use_ssr_corrections && ssr_products_loaded_);
    std::vector<BroadcastMeasurementCache> broadcast_cache(valid_obs.size());

    auto buildMeasurements = [&](const Vector3d& current_position,
                                 bool apply_elevation_mask = true) {
        std::vector<MeasurementModel> measurements;
        measurements.reserve(valid_obs.size());
        const double configured_elevation_mask =
            spp_config_.elevation_mask_override_deg >= 0.0
                ? spp_config_.elevation_mask_override_deg
                : config_.elevation_mask;
        const double min_elevation_rad =
            elevationMaskRadians(configured_elevation_mask);
        const bool apply_atmosphere =
            spp_config_.mrtklib_iflc_code_bias ||
            (spp_config_.apply_atmospheric_corrections &&
             (config_.use_ionosphere_model || config_.use_troposphere_model));

        double rcv_lat = 0.0;
        double rcv_lon = 0.0;
        double rcv_h = 0.0;
        ecef2geodetic(current_position, rcv_lat, rcv_lon, rcv_h);

        for (size_t observation_index = 0;
             observation_index < valid_obs.size(); ++observation_index) {
            const auto& spp_obs = valid_obs[observation_index];
            const Observation& obs = spp_obs.observation;
            Vector3d sat_pos;
            Vector3d sat_vel;
            double sat_clk = 0.0;
            double sat_clk_drift = 0.0;
            bool precise_orbit_clock = false;
            bool ssr_orbit_clock_applied = false;
            bool ssr_code_bias_applied = false;
            Vector3d ssr_orbit_correction = Vector3d::Zero();
            double ssr_clock_correction_m = 0.0;
            double ssr_code_bias_m = 0.0;
            int ssr_orbit_iode = -1;
            std::map<uint8_t, double> ssr_code_biases;
            const bool ssr_enabled =
                spp_config_.use_ssr_corrections && ssr_products_loaded_;
            const bool ssr_ok = ssr_enabled &&
                ssr_products_.interpolateCorrection(
                    obs.satellite,
                    time,
                    ssr_orbit_correction,
                    ssr_clock_correction_m,
                    nullptr,
                    &ssr_code_biases,
                    nullptr,
                    nullptr,
                    nullptr,
                    nullptr,
                    nullptr,
                    0,
                    &ssr_orbit_iode,
                    nullptr,
                    nullptr,
                    !spp_config_.mrtklib_iflc_code_bias,
                    nullptr,
                    nullptr,
                    spp_config_.mrtklib_iflc_code_bias
                        ? SSRClockSelectionPolicy::MrtklibLiteralBaseHold
                        : SSRClockSelectionPolicy::MergedInterpolate);

            const double transmit_pseudorange =
                spp_obs.transmit_pseudorange > 0.0
                    ? spp_obs.transmit_pseudorange
                    : obs.pseudorange;
            double travel_time = transmit_pseudorange / constants::SPEED_OF_LIGHT;
            GNSSTime tx_time = time - travel_time;
            if (spp_config_.use_precise_products && precise_products_loaded_) {
                bool precise_clock_available = false;
                precise_orbit_clock = precise_products_.interpolateOrbitClock(
                    obs.satellite,
                    time,
                    sat_pos,
                    sat_vel,
                    sat_clk,
                    sat_clk_drift,
                    &precise_clock_available);
                // Satellites without a precise orbit and clock are dropped
                // rather than mixed in on broadcast clocks (RTKLIB
                // EPHOPT_PREC behaviour; see ppp_corrections.cpp).
                if (!precise_orbit_clock || !precise_clock_available) {
                    continue;
                }
                const double initial_distance = (sat_pos - current_position).norm();
                if (!std::isfinite(initial_distance) || initial_distance <= 0.0) {
                    continue;
                }
                travel_time = initial_distance / constants::SPEED_OF_LIGHT;
                sat_pos -= sat_vel * travel_time;
                sat_clk -= sat_clk_drift * travel_time;
                tx_time = time - travel_time;
                // Product clocks exclude the periodic relativistic term.
                sat_clk += preciseClockRelativisticCorrection(sat_pos, sat_vel);
            }

            if (!precise_orbit_clock && spp_config_.mrtklib_iflc_code_bias) {
                Ephemeris clock_eph_value;
                const Ephemeris* clock_eph = nullptr;
                if (obs.satellite.system == GNSSSystem::Galileo) {
                    double min_age = std::numeric_limits<double>::infinity();
                    for (const auto& candidate : nav.getEphemeris(obs.satellite)) {
                        if (!(candidate.data_source_code & (1 << 9)) ||
                            candidate.toe - time >= 0.0 || !candidate.isValid(time)) {
                            continue;
                        }
                        const double age = candidate.getAge(time);
                        if (age <= min_age) {
                            min_age = age;
                            clock_eph_value = candidate;
                            clock_eph = &clock_eph_value;
                        }
                    }
                } else {
                    if (const Ephemeris* selected =
                            nav.getEphemeris(obs.satellite, time)) {
                        clock_eph_value = *selected;
                        clock_eph = &clock_eph_value;
                    }
                }
                if (clock_eph == nullptr) continue;

                // satposs() first calls ephclk() with the ordinary broadcast
                // ephemeris selection (IODE=-1).  This clock is used only to
                // refine the transmission epoch and deliberately excludes
                // relativity.
                const double tc0 = tx_time - clock_eph->toc;
                double tc = tc0;
                for (int iteration = 0; iteration < 2; ++iteration) {
                    const double polynomial = clock_eph->af0 +
                        clock_eph->af1 * tc + clock_eph->af2 * tc * tc;
                    tc = tc0 - polynomial;
                }
                const double broadcast_clock = clock_eph->af0 +
                    clock_eph->af1 * tc + clock_eph->af2 * tc * tc;
                tx_time = tx_time - broadcast_clock;

                // satpos_ssr() then switches to the ephemeris referenced by
                // the SSR orbit IODE.  Using the ephclk() ephemeris here as
                // well is observably wrong around an IODE transition (for
                // example QZSS J02 in the Tokyo run2 parity fixture).
                const Ephemeris* state_eph =
                    ssr_orbit_iode < 0
                        ? clock_eph
                        : nav.getEphemeris(
                              obs.satellite, time, ssr_orbit_iode);
                if (state_eph == nullptr ||
                    (ssr_orbit_iode >= 0 &&
                     static_cast<int>(state_eph->iode) != ssr_orbit_iode)) {
                    continue;
                }
                if (!state_eph->calculateSatelliteState(
                        tx_time, sat_pos, sat_vel, sat_clk, sat_clk_drift,
                        true)) {
                    continue;
                }
            } else if (!precise_orbit_clock) {
                auto& cached = broadcast_cache[observation_index];
                if (cache_broadcast_measurements) {
                    if (!cached.state_attempted) {
                        cached.state_attempted = true;
                        cached.state_valid = nav.calculateSatelliteState(
                            obs.satellite,
                            tx_time,
                            sat_pos,
                            sat_vel,
                            sat_clk,
                            sat_clk_drift,
                            ssr_orbit_iode);
                        if (cached.state_valid) {
                            tx_time = tx_time - sat_clk;
                            cached.state_valid = nav.calculateSatelliteState(
                                obs.satellite,
                                tx_time,
                                sat_pos,
                                sat_vel,
                                sat_clk,
                                sat_clk_drift,
                                ssr_orbit_iode);
                            if (cached.state_valid) {
                                cached.corrected_transmit_time = tx_time;
                            }
                        }
                        cached.satellite_position = sat_pos;
                        cached.satellite_velocity = sat_vel;
                        cached.satellite_clock_bias = sat_clk;
                        cached.satellite_clock_drift = sat_clk_drift;
                    } else {
                        if (!cached.state_valid) {
                            continue;
                        }
                        sat_pos = cached.satellite_position;
                        sat_vel = cached.satellite_velocity;
                        sat_clk = cached.satellite_clock_bias;
                        sat_clk_drift = cached.satellite_clock_drift;
                        tx_time = cached.corrected_transmit_time;
                    }
                    if (!cached.state_valid) {
                        continue;
                    }
                } else {
                    if (!nav.calculateSatelliteState(obs.satellite, tx_time,
                                                     sat_pos, sat_vel, sat_clk, sat_clk_drift,
                                                     ssr_orbit_iode)) {
                        continue;
                    }

                    tx_time = tx_time - sat_clk;
                    if (!nav.calculateSatelliteState(obs.satellite, tx_time,
                                                     sat_pos, sat_vel, sat_clk, sat_clk_drift,
                                                     ssr_orbit_iode)) {
                        continue;
                    }
                }
            }

            if (ssr_ok) {
                if (!precise_orbit_clock) {
                    Vector3d orbit_correction_ecef = ssr_orbit_correction;
                    if (ssr_products_.orbitCorrectionsAreRac()) {
                        orbit_correction_ecef =
                            ppp_utils::ssrRacToEcef(sat_pos, sat_vel, ssr_orbit_correction);
                    }
                    if (orbit_correction_ecef.allFinite() &&
                        std::isfinite(ssr_clock_correction_m)) {
                        sat_pos += orbit_correction_ecef;
                        sat_clk += ssr_clock_correction_m / constants::SPEED_OF_LIGHT;
                        ssr_orbit_correction = orbit_correction_ecef;
                        ssr_orbit_clock_applied =
                            orbit_correction_ecef.norm() > 0.0 ||
                            std::abs(ssr_clock_correction_m) > 0.0;
                    }
                }
                ssr_code_bias_m = observationSsrCodeBiasMeters(
                    obs.satellite.system,
                    spp_obs.primary_signal,
                    spp_obs.secondary_signal,
                    spp_obs.ionosphere_free,
                    spp_obs.primary_coeff,
                    spp_obs.secondary_coeff,
                    ssr_code_biases);
                ssr_code_bias_applied =
                    std::isfinite(ssr_code_bias_m) && std::abs(ssr_code_bias_m) > 0.0;
                if (!std::isfinite(ssr_code_bias_m)) {
                    ssr_code_bias_m = 0.0;
                    ssr_code_bias_applied = false;
                }
            }

            double signal_travel = (sat_pos - current_position).norm() / constants::SPEED_OF_LIGHT;
            double angle = constants::OMEGA_E * signal_travel;
            Eigen::Matrix3d earth_rotation;
            earth_rotation << std::cos(angle),  std::sin(angle), 0.0,
                             -std::sin(angle),  std::cos(angle), 0.0,
                              0.0,              0.0,             1.0;
            Vector3d corrected_sat_pos =
                spp_config_.mrtklib_iflc_code_bias
                    ? sat_pos
                    : earth_rotation * sat_pos;
            // Rotate the satellite velocity by the same Earth-rotation frame
            // correction applied to its position, so the Doppler velocity LS
            // (spp_velocity::solveVelocity) sees a satellite state consistent
            // with corrected_sat_pos rather than mixing an uncorrected
            // velocity vector with a corrected position.
            Vector3d corrected_sat_vel =
                spp_config_.mrtklib_iflc_code_bias
                    ? sat_vel
                    : earth_rotation * sat_vel;

            auto geom = nav.calculateGeometry(current_position, corrected_sat_pos);
            if (apply_elevation_mask && geom.elevation < min_elevation_rad) {
                continue;
            }
            // The CLAS benchmark enables MRTKLIB's rover SNR mask on both
            // IFLC code slots. The native scalar SNR gate is evaluated before
            // geometry and cannot reproduce its elevation interpolation.
            // combinedSnr() is the minimum of the two code C/N0 values, so
            // this single comparison is equivalent to testsnr() on P[0] and
            // P[1]. At Tokyo run2 tow=178509.6 this rejects the weak G04 code
            // and changes the seed from 63.3 m to 35.75 m (MRTKLIB: 35.73 m),
            // restoring the same maxdiffp branch.
            if (spp_config_.mrtklib_clas_snr_mask &&
                obs.snr < spp_utils::mrtklibClasSnrThresholdDbHz(
                              geom.elevation)) {
                continue;
            }

            double trop_delay = 0.0;
            // pntpos() uses the broadcast Saastamoinen correction for its
            // standalone code solution even when the subsequent CLAS PPP
            // filter has troposphere estimation/correction disabled.
            const bool trop_corrected = apply_atmosphere &&
                (config_.use_troposphere_model ||
                 spp_config_.mrtklib_iflc_code_bias);
            if (trop_corrected) {
                trop_delay = models::tropDelaySaastamoinen(current_position, geom.elevation);
            }

            const Ephemeris* eph = nullptr;
            if (cache_broadcast_measurements) {
                auto& cached = broadcast_cache[observation_index];
                if (!cached.ephemeris_lookup_attempted) {
                    cached.ephemeris_lookup_attempted = true;
                    cached.ephemeris = nav.getEphemeris(obs.satellite, tx_time);
                }
                eph = cached.ephemeris;
            } else {
                eph = nav.getEphemeris(obs.satellite, tx_time);
            }
            if (!eph) {
                continue;
            }
            // MRTKLIB var_uraeph() maps a negative Galileo SISA to VAR_MAX
            // and rescode() excludes that satellite.  The tokyo/run2 E12
            // broadcast record carries SISA=-1; admitting it shifts the
            // reset SPP seed even though the CLAS mask later rejects it.
            if (spp_config_.mrtklib_iflc_code_bias &&
                (!std::isfinite(eph->sv_accuracy) || eph->sv_accuracy < 0.0)) {
                continue;
            }

            double iono_delay = 0.0;
            bool iono_corrected = false;
            bool ionex_applied = false;
            if (spp_obs.ionosphere_free) {
                iono_corrected = true;
            } else if (apply_atmosphere && config_.use_ionosphere_model &&
                       spp_config_.use_ionex_corrections &&
                       ionex_products_loaded_) {
                double ipp_lat_deg = 0.0;
                double ipp_lon_deg = 0.0;
                double mapping_factor = 0.0;
                double vertical_tecu = 0.0;
                if (ionexPiercePointAndMapping(
                        ionex_products_,
                        current_position,
                        geom.azimuth,
                        geom.elevation,
                        ipp_lat_deg,
                        ipp_lon_deg,
                        mapping_factor) &&
                    ionex_products_.interpolateTecu(
                        time, ipp_lat_deg, ipp_lon_deg, vertical_tecu, nullptr)) {
                    iono_delay = ionosphereDelayMetersFromTecu(
                        obs.signal, eph, mapping_factor * vertical_tecu);
                    if (std::isfinite(iono_delay) && std::abs(iono_delay) > 0.0) {
                        iono_corrected = true;
                        ionex_applied = true;
                    } else {
                        iono_delay = 0.0;
                    }
                }
            }
            if (!iono_corrected &&
                apply_atmosphere &&
                config_.use_ionosphere_model &&
                nav.ionosphere_model.valid) {
                iono_delay = models::ionoDelayKlobuchar(
                    rcv_lat, rcv_lon, geom.azimuth, geom.elevation,
                    time.tow,
                    nav.ionosphere_model.alpha,
                    nav.ionosphere_model.beta);

                const double signal_frequency = signalFrequencyHz(obs.signal, eph);
                if (signal_frequency > 0.0) {
                    const double freq_scale = constants::GPS_L1_FREQ / signal_frequency;
                    iono_delay *= freq_scale * freq_scale;
                }
                iono_corrected = true;
            }

            double dcb_bias_m = 0.0;
            if (!ssr_code_bias_applied &&
                spp_config_.use_dcb_corrections &&
                dcb_products_loaded_) {
                dcb_bias_m = observationDcbBiasMeters(
                    dcb_products_,
                    time,
                    obs.satellite,
                    spp_obs.primary_signal,
                    spp_obs.secondary_signal,
                    spp_obs.ionosphere_free,
                    spp_obs.primary_coeff,
                    spp_obs.secondary_coeff);
                if (!std::isfinite(dcb_bias_m)) {
                    dcb_bias_m = 0.0;
                }
            }

            double group_delay =
                spp_config_.use_official_no_explicit_code_bias
                    ? 0.0
                    : groupDelayCorrectionMeters(
                          obs, *eph,
                          spp_config_.use_signal_specific_galileo_group_delay);
            if (spp_obs.ionosphere_free) {
                Observation primary_obs = obs;
                primary_obs.signal = spp_obs.primary_signal;
                Observation secondary_obs = obs;
                secondary_obs.signal = spp_obs.secondary_signal;
                group_delay =
                    spp_config_.use_official_no_explicit_code_bias
                        ? 0.0
                        : spp_obs.primary_coeff * groupDelayCorrectionMeters(
                              primary_obs, *eph,
                              spp_config_.use_signal_specific_galileo_group_delay) +
                              spp_obs.secondary_coeff * groupDelayCorrectionMeters(
                                  secondary_obs, *eph,
                                  spp_config_.use_signal_specific_galileo_group_delay);
                if (iflcGroupDelayUsesGamma(spp_config_, obs.satellite.system)) {
                    group_delay = gpsQzssIflcGroupDelayMeters(
                        *eph, spp_obs.primary_signal, spp_obs.secondary_signal,
                        spp_obs.primary_coeff, spp_obs.secondary_coeff, group_delay);
                }
                // MRTKLIB prange() forms GPS/QZSS IFLC directly from P1/P2;
                // broadcast TGD is only removed on its single-frequency
                // branch. Galileo I/NAV follows the same direct-combination
                // path (the optional F/NAV BGD_E5aE5b adjustment is not used
                // by the CLAS benchmark selection).
                if (spp_config_.mrtklib_iflc_code_bias &&
                    (obs.satellite.system == GNSSSystem::GPS ||
                     obs.satellite.system == GNSSSystem::QZSS ||
                     obs.satellite.system == GNSSSystem::Galileo)) {
                    group_delay = 0.0;
                }
            }

            double corrected_pr = obs.pseudorange
                                  + sat_clk * constants::SPEED_OF_LIGHT
                                  - trop_delay
                                  - iono_delay
                                  - group_delay
                                  - ssr_code_bias_m
                                  - dcb_bias_m;

            double sin_el = std::sin(geom.elevation);
            if (sin_el < 0.1) {
                sin_el = 0.1;
            }

            double variance = spp_config_.pseudorange_sigma * spp_config_.pseudorange_sigma /
                              (sin_el * sin_el);
            if (spp_config_.mrtklib_iflc_code_bias) {
                const double measurement_variance =
                    9.0 * (1.0 + 0.25 / sin_el);
                const double trop_variance =
                    0.09 / ((sin_el + 0.1) * (sin_el + 0.1));
                variance = measurement_variance + trop_variance +
                           mrtklibBroadcastVarianceM2(
                               obs.satellite.system, eph->sv_accuracy);
            }
            if (spp_config_.use_variance_model) {
                spp_utils::MeasurementVarianceInputs variance_inputs;
                variance_inputs.elevation_rad = geom.elevation;
                variance_inputs.snr_dbhz = obs.snr;
                variance_inputs.pseudorange_sigma_m = spp_config_.pseudorange_sigma;
                variance_inputs.ionosphere_delay_m = iono_delay;
                variance_inputs.troposphere_delay_m = trop_delay;
                variance_inputs.ionosphere_corrected = iono_corrected;
                variance_inputs.troposphere_corrected = trop_corrected;
                variance_inputs.snr_reference_dbhz = spp_config_.snr_reference_dbhz;
                variance_inputs.ionosphere_sigma_scale = spp_config_.ionosphere_sigma_scale;
                variance_inputs.troposphere_sigma_scale = spp_config_.troposphere_sigma_scale;
                variance = spp_utils::calculatePseudorangeVariance(variance_inputs);
            }
            if (!spp_config_.mrtklib_iflc_code_bias) {
                variance *= std::max(1.0, spp_obs.variance_scale);
            }
            if (!std::isfinite(variance) || variance <= 0.0) {
                continue;
            }

            MeasurementModel measurement;
            measurement.spp_observation = spp_obs;
            measurement.satellite_position = corrected_sat_pos;
            measurement.satellite_velocity = corrected_sat_vel;
            measurement.satellite_clock_drift = sat_clk_drift;
            measurement.has_doppler = obs.has_doppler && obs.doppler != 0.0;
            measurement.doppler_hz = obs.doppler;
            measurement.signal_frequency_hz = signalFrequencyHz(obs.signal, eph);
            measurement.clock_group =
                spp_config_.mrtklib_iflc_code_bias &&
                        obs.satellite.system == GNSSSystem::QZSS
                    ? GNSSSystem::QZSS
                    : clockBiasGroup(obs.satellite.system);
            measurement.corrected_pseudorange = corrected_pr;
            measurement.elevation = geom.elevation;
            measurement.variance = variance;
            measurement.weight = 1.0 / variance;
            measurement.precise_orbit_clock = precise_orbit_clock;
            measurement.ssr_orbit_correction_m =
                ssr_orbit_clock_applied ? ssr_orbit_correction.norm() : 0.0;
            measurement.ssr_clock_correction_m =
                ssr_orbit_clock_applied ? ssr_clock_correction_m : 0.0;
            measurement.ssr_code_bias_m = ssr_code_bias_m;
            measurement.ssr_orbit_clock_applied = ssr_orbit_clock_applied;
            measurement.ssr_code_bias_applied = ssr_code_bias_applied;
            measurement.ionex_correction_m =
                ionex_applied ? iono_delay : 0.0;
            measurement.ionex_applied =
                ionex_applied &&
                std::abs(measurement.ionex_correction_m) > 0.0;
            measurement.dcb_correction_m = dcb_bias_m;
            measurement.dcb_applied =
                !ssr_code_bias_applied &&
                spp_config_.use_dcb_corrections &&
                std::isfinite(dcb_bias_m) &&
                std::abs(dcb_bias_m) > 0.0;
            if (measurement.clock_group == GNSSSystem::UNKNOWN) {
                continue;
            }
            measurements.push_back(measurement);
        }

        return measurements;
    };

    Vector3d position = estimated_position_;
    double clock_bias = receiver_clock_bias_;
    std::map<GNSSSystem, double> bias_estimates;
    std::vector<MeasurementModel> final_measurements;
    GNSSSystem final_reference_group = GNSSSystem::UNKNOWN;
    std::vector<GNSSSystem> final_bias_groups;
    int robust_weighted_measurements = 0;
    double min_robust_weight_factor = 1.0;
    int adaptive_robust_activations = 0;
    int adaptive_robust_tail_measurements = 0;

    bool cold_start_settled = !cold_start;
    // The unmasked cold-start iterations (Newton from a ~24000 km seed) are not
    // counted against the regular iteration budget.
    constexpr int kColdStartExtraIterations = 5;
    const int max_iterations =
        spp_config_.max_iterations + (cold_start ? kColdStartExtraIterations : 0);
    // MRTKLIB estpos() exclsat() state: the previous iteration's residuals
    // and its rescode() row count, and the satellites excluded so far.
    std::set<SatelliteId> large_residual_excluded;
    std::vector<std::pair<SatelliteId, double>> previous_residuals;
    int previous_rows = 0;
    const auto drop_large_residual_excluded =
        [&](std::vector<MeasurementModel>& rows) {
            if (large_residual_excluded.empty()) return;
            rows.erase(
                std::remove_if(rows.begin(), rows.end(),
                               [&](const MeasurementModel& row) {
                                   return large_residual_excluded.count(
                                              row.spp_observation.observation.satellite) > 0;
                               }),
                rows.end());
        };
    for (int iter = 0; iter < max_iterations; ++iter) {
        const double exclusion_m = spp_config_.large_residual_exclusion_m;
        if (iter > 0 && exclusion_m > 0.0 && !previous_residuals.empty() &&
            previous_rows > spp_config_.large_residual_exclusion_min_rows) {
            const double threshold2 = exclusion_m * exclusion_m;
            double sum2 = 0.0;
            for (const auto& [_, residual] : previous_residuals) {
                sum2 += residual * residual;
            }
            if (sum2 / static_cast<double>(previous_residuals.size()) <= threshold2) {
                for (const auto& [satellite, residual] : previous_residuals) {
                    if (residual * residual > threshold2) {
                        large_residual_excluded.insert(satellite);
                    }
                }
            }
        }
        const bool iteration_masked = cold_start_settled;
        auto measurements = buildMeasurements(position, iteration_masked);
        drop_large_residual_excluded(measurements);
        if (measurements.size() < 4) {
            solution.status = SolutionStatus::NONE;
            return solution;
        }

        std::map<GNSSSystem, int> group_counts;
        for (const auto& measurement : measurements) {
            group_counts[measurement.clock_group]++;
        }

        const GNSSSystem reference_group = selectReferenceClockGroup(group_counts);
        std::vector<GNSSSystem> bias_groups;
        if (spp_config_.model_intersystem_bias) {
            for (const auto& [group, count] : group_counts) {
                if (count <= 0 || group == reference_group || !usesSeparateClockBias(group)) {
                    continue;
                }
                bias_groups.push_back(group);
            }
        }

        const int n = static_cast<int>(measurements.size());
        const int num_unknowns = 4 + static_cast<int>(bias_groups.size());
        if (n < num_unknowns) {
            solution.status = SolutionStatus::NONE;
            return solution;
        }

        std::map<GNSSSystem, int> bias_columns;
        for (int i = 0; i < static_cast<int>(bias_groups.size()); ++i) {
            bias_columns[bias_groups[i]] = 4 + i;
        }

        // Barometer height row (transient; absent unless solvePositionBaroAided
        // armed it), appended after the n measurement rows.
        const int baro_rows = baro_prior_active_ ? 1 : 0;
        MatrixXd H = MatrixXd::Zero(n, num_unknowns);
        VectorXd residuals = VectorXd::Zero(n);
        MatrixXd weighted_H = MatrixXd::Zero(n + baro_rows, num_unknowns);
        VectorXd weighted_residuals = VectorXd::Zero(n + baro_rows);
        int iteration_robust_weighted_measurements = 0;
        double iteration_min_robust_weight_factor = 1.0;
        int iteration_tail_measurements = 0;

        for (int i = 0; i < n; ++i) {
            const auto& measurement = measurements[i];
            const Vector3d los = (measurement.satellite_position - position).normalized();
            double geometric_range =
                (measurement.satellite_position - position).norm();
            if (spp_config_.mrtklib_iflc_code_bias) {
                // MRTKLIB geodist(): retain the unrotated transmit-time
                // satellite position and add the first-order Earth-rotation
                // term to the scalar range.  Its design-vector `e` is also
                // formed from that unrotated position.
                geometric_range += constants::OMEGA_E *
                    (measurement.satellite_position.x() * position.y() -
                     measurement.satellite_position.y() * position.x()) /
                    constants::SPEED_OF_LIGHT;
            }

            H(i, 0) = -los(0);
            H(i, 1) = -los(1);
            H(i, 2) = -los(2);
            H(i, 3) = 1.0;

            double predicted = geometric_range + clock_bias;
            const auto bias_col_it = bias_columns.find(measurement.clock_group);
            if (bias_col_it != bias_columns.end()) {
                predicted += bias_estimates[measurement.clock_group];
                H(i, bias_col_it->second) = 1.0;
            }

            residuals(i) = measurement.corrected_pseudorange - predicted;
        }
        previous_residuals.clear();
        for (int i = 0; i < n; ++i) {
            previous_residuals.emplace_back(
                measurements[i].spp_observation.observation.satellite, residuals(i));
        }
        // rescode() appends one rank constraint per unused NT=7 time system.
        previous_rows = n + std::max(0, 7 - static_cast<int>(group_counts.size()));

        bool robust_weighting_active = spp_config_.enable_robust_weighting && iter > 0;
        if (robust_weighting_active &&
            spp_config_.enable_adaptive_robust_weighting) {
            const double activation_threshold =
                std::max(spp_config_.robust_weight_threshold_sigma,
                         spp_config_.adaptive_robust_activation_threshold_sigma);
            for (int i = 0; i < n; ++i) {
                const double sigma_m = std::sqrt(measurements[i].variance);
                if (!std::isfinite(residuals(i)) ||
                    !std::isfinite(sigma_m) ||
                    sigma_m <= 0.0) {
                    continue;
                }
                const double normalized_residual = std::abs(residuals(i)) / sigma_m;
                if (normalized_residual > activation_threshold) {
                    ++iteration_tail_measurements;
                }
            }
            const int min_tail_count =
                std::max(1, spp_config_.adaptive_robust_min_tail_measurements);
            const double min_tail_fraction =
                std::clamp(spp_config_.adaptive_robust_min_tail_fraction, 0.0, 1.0);
            const double tail_fraction =
                static_cast<double>(iteration_tail_measurements) /
                static_cast<double>(std::max(1, n));
            robust_weighting_active =
                iteration_tail_measurements >= min_tail_count &&
                tail_fraction >= min_tail_fraction;
        }
        if (robust_weighting_active &&
            spp_config_.enable_adaptive_robust_weighting) {
            ++adaptive_robust_activations;
            adaptive_robust_tail_measurements += iteration_tail_measurements;
        }

        for (int i = 0; i < n; ++i) {
            const auto& measurement = measurements[i];
            double robust_factor = 1.0;
            if (robust_weighting_active) {
                robust_factor = robustHuberWeightFactor(
                    residuals(i),
                    std::sqrt(measurement.variance),
                    spp_config_.robust_weight_threshold_sigma,
                    spp_config_.robust_weight_min_factor);
                if (robust_factor < 0.999999) {
                    ++iteration_robust_weighted_measurements;
                    iteration_min_robust_weight_factor =
                        std::min(iteration_min_robust_weight_factor, robust_factor);
                }
            }

            const double sqrt_weight = std::sqrt(measurement.weight * robust_factor);
            weighted_H.row(i) = H.row(i) * sqrt_weight;
            weighted_residuals(i) = residuals(i) * sqrt_weight;
        }
        if (baro_rows == 1) {
            double lat = 0.0, lon = 0.0, h = 0.0;
            ecef2geodetic(position, lat, lon, h);
            const double inv_sigma = 1.0 / baro_prior_sigma_m_;
            weighted_H(n, 0) = std::cos(lat) * std::cos(lon) * inv_sigma;
            weighted_H(n, 1) = std::cos(lat) * std::sin(lon) * inv_sigma;
            weighted_H(n, 2) = std::sin(lat) * inv_sigma;
            weighted_residuals(n) = (baro_prior_height_m_ - h) * inv_sigma;
        }

        VectorXd dx;
        if (spp_config_.mrtklib_iflc_code_bias) {
            // MRTKLIB lsq(): Q=inv(A*A'), x=Q*A*y.  Reproduce the normal
            // equation solve on the literal SPP seed path; QR's different
            // rounding is otherwise carried into every 15-epoch float reset.
            const MatrixXd normal = weighted_H.transpose() * weighted_H;
            const VectorXd rhs = weighted_H.transpose() * weighted_residuals;
            Eigen::FullPivLU<MatrixXd> lu(normal);
            if (lu.rank() < num_unknowns) {
                solution.status = SolutionStatus::NONE;
                return solution;
            }
            dx = lu.solve(rhs);
        } else {
            Eigen::ColPivHouseholderQR<MatrixXd> qr(weighted_H);
            if (qr.rank() < num_unknowns) {
                solution.status = SolutionStatus::NONE;
                return solution;
            }
            dx = qr.solve(weighted_residuals);
        }
        if (!dx.allFinite()) {
            solution.status = SolutionStatus::NONE;
            return solution;
        }

        position += dx.head<3>();
        clock_bias += dx(3);
        for (int i = 0; i < static_cast<int>(bias_groups.size()); ++i) {
            bias_estimates[bias_groups[i]] += dx(4 + i);
        }

        final_measurements = std::move(measurements);
        final_reference_group = reference_group;
        final_bias_groups = bias_groups;
        robust_weighted_measurements = iteration_robust_weighted_measurements;
        min_robust_weight_factor =
            iteration_robust_weighted_measurements > 0
                ? iteration_min_robust_weight_factor
                : 1.0;

        const double convergence_norm =
            spp_config_.mrtklib_iflc_code_bias
                ? dx.norm()
                : dx.head<3>().norm();
        if (!cold_start_settled && dx.head<3>().norm() < kColdStartSettledStepM) {
            cold_start_settled = true;
        }
        if (iteration_masked &&
            convergence_norm < spp_config_.position_convergence_threshold) {
            solution.iterations = iter + 1;
            break;
        }
        if (iter == max_iterations - 1) {
            solution.iterations = max_iterations;
        }
    }

    final_measurements = buildMeasurements(position);
    drop_large_residual_excluded(final_measurements);
    if (final_measurements.size() < 4) {
        solution.status = SolutionStatus::NONE;
        return solution;
    }

    std::map<GNSSSystem, int> final_group_counts;
    for (const auto& measurement : final_measurements) {
        final_group_counts[measurement.clock_group]++;
    }
    final_reference_group = selectReferenceClockGroup(final_group_counts);
    final_bias_groups.clear();
    if (spp_config_.model_intersystem_bias) {
        for (const auto& [group, count] : final_group_counts) {
            if (count <= 0 || group == final_reference_group || !usesSeparateClockBias(group)) {
                continue;
            }
            final_bias_groups.push_back(group);
        }
    }

    std::map<GNSSSystem, int> final_bias_columns;
    for (int i = 0; i < static_cast<int>(final_bias_groups.size()); ++i) {
        final_bias_columns[final_bias_groups[i]] = 4 + i;
    }

    VectorXd final_residuals = VectorXd::Zero(static_cast<int>(final_measurements.size()));
    std::vector<Vector3d> final_sat_positions;
    final_sat_positions.reserve(final_measurements.size());
    for (int i = 0; i < static_cast<int>(final_measurements.size()); ++i) {
        const auto& measurement = final_measurements[i];
        double geometric_range =
            (measurement.satellite_position - position).norm();
        if (spp_config_.mrtklib_iflc_code_bias) {
            geometric_range += constants::OMEGA_E *
                (measurement.satellite_position.x() * position.y() -
                 measurement.satellite_position.y() * position.x()) /
                constants::SPEED_OF_LIGHT;
        }
        double predicted = geometric_range + clock_bias;
        const auto bias_col_it = final_bias_columns.find(measurement.clock_group);
        if (bias_col_it != final_bias_columns.end()) {
            predicted += bias_estimates[measurement.clock_group];
        }
        final_residuals(i) = measurement.corrected_pseudorange - predicted;
        final_sat_positions.push_back(measurement.satellite_position);
    }

    const int final_num_unknowns = 4 + static_cast<int>(final_bias_groups.size());
    const int final_degrees_of_freedom =
        static_cast<int>(final_measurements.size()) - final_num_unknowns;

    const auto calculatePositionCovariance = [&]() {
        const Matrix3d fallback_covariance =
            Matrix3d::Identity() *
            (kSppFallbackPositionSigmaM * kSppFallbackPositionSigmaM);
        if (final_measurements.size() < static_cast<size_t>(final_num_unknowns) ||
            final_num_unknowns < 4) {
            return fallback_covariance;
        }

        MatrixXd geometry = MatrixXd::Zero(
            static_cast<int>(final_measurements.size()), final_num_unknowns);
        for (int i = 0; i < static_cast<int>(final_measurements.size()); ++i) {
            const auto& measurement = final_measurements[static_cast<size_t>(i)];
            const Vector3d delta = measurement.satellite_position - position;
            const double range = delta.norm();
            if (!std::isfinite(range) || range <= 0.0 ||
                !std::isfinite(measurement.variance) ||
                measurement.variance <= 0.0) {
                return fallback_covariance;
            }

            const Vector3d los = delta / range;
            geometry(i, 0) = -los.x();
            geometry(i, 1) = -los.y();
            geometry(i, 2) = -los.z();
            geometry(i, 3) = 1.0;
            const auto bias_column = final_bias_columns.find(measurement.clock_group);
            if (bias_column != final_bias_columns.end()) {
                geometry(i, bias_column->second) = 1.0;
            }
        }

        MatrixXd normal = MatrixXd::Zero(final_num_unknowns, final_num_unknowns);
        for (int i = 0; i < geometry.rows(); ++i) {
            const double weight = 1.0 / final_measurements[static_cast<size_t>(i)].variance;
            if (!std::isfinite(weight) || weight <= 0.0) {
                return fallback_covariance;
            }
            normal.noalias() += weight * geometry.row(i).transpose() * geometry.row(i);
        }
        if (baro_prior_active_) {
            double lat = 0.0, lon = 0.0, h = 0.0;
            ecef2geodetic(position, lat, lon, h);
            const Vector3d up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon),
                              std::sin(lat));
            normal.topLeftCorner<3, 3>().noalias() +=
                (1.0 / (baro_prior_sigma_m_ * baro_prior_sigma_m_)) * up * up.transpose();
        }
        normal = 0.5 * (normal + normal.transpose());
        if (!normal.allFinite()) {
            return fallback_covariance;
        }

        const Eigen::SelfAdjointEigenSolver<MatrixXd> normal_eigen_solver(normal);
        if (normal_eigen_solver.info() != Eigen::Success ||
            !normal_eigen_solver.eigenvalues().allFinite()) {
            return fallback_covariance;
        }
        const double max_eigenvalue = normal_eigen_solver.eigenvalues().maxCoeff();
        const double min_eigenvalue = normal_eigen_solver.eigenvalues().minCoeff();
        const double relative_tolerance =
            1e-12 * std::max(1.0, std::abs(max_eigenvalue));
        if (!std::isfinite(max_eigenvalue) ||
            !std::isfinite(min_eigenvalue) ||
            min_eigenvalue <= relative_tolerance) {
            return fallback_covariance;
        }

        const VectorXd inverse_eigenvalues =
            normal_eigen_solver.eigenvalues().cwiseInverse();
        const MatrixXd full_covariance =
            normal_eigen_solver.eigenvectors() *
            inverse_eigenvalues.asDiagonal() *
            normal_eigen_solver.eigenvectors().transpose();
        if (!full_covariance.allFinite() || full_covariance.rows() < 3) {
            return fallback_covariance;
        }

        const Matrix3d covariance = 0.5 *
            (full_covariance.block(0, 0, 3, 3) +
             full_covariance.block(0, 0, 3, 3).transpose());
        const Eigen::SelfAdjointEigenSolver<Matrix3d> covariance_eigen_solver(covariance);
        if (covariance_eigen_solver.info() != Eigen::Success ||
            !covariance.allFinite() ||
            covariance_eigen_solver.eigenvalues().minCoeff() < -1e-10) {
            return fallback_covariance;
        }
        return covariance;
    };

    solution.position_covariance = calculatePositionCovariance();
    const double final_residual_rms = residualRms(final_residuals);
    const double final_max_abs_residual = maxAbsResidual(final_residuals);
    double final_chi_square = 0.0;
    for (int i = 0; i < static_cast<int>(final_measurements.size()); ++i) {
        final_chi_square += final_residuals(i) * final_residuals(i) /
                            final_measurements[i].variance;
    }
    const double final_chi_square_per_dof =
        final_degrees_of_freedom > 0
            ? final_chi_square / static_cast<double>(final_degrees_of_freedom)
            : 0.0;

    std::vector<SPPObservation> final_observations;
    final_observations.reserve(final_measurements.size());
    for (const auto& measurement : final_measurements) {
        final_observations.push_back(measurement.spp_observation);
    }

    // Re-solves without some of the satellites, starting from here.
    const auto resolveWith = [&](const std::vector<SPPObservation>& inliers) {
        if (cold_start) {
            // Warm-start the re-solve from the converged position rather
            // than from the crude cold-start seed.
            estimated_position_ = position;
            position_is_cold_start_seed_ = false;
        }
        return solvePositionLS(inliers, nav, time, false);
    };

    if (allow_qc_rejection && spp_config_.joint_fde_max_exclusions > 0 && !baro_prior_active_ &&
        final_degrees_of_freedom > 0) {
        std::vector<spp_utils::FaultTestRow> rows;
        rows.reserve(final_measurements.size());
        for (std::size_t i = 0; i < final_measurements.size(); ++i) {
            const auto& measurement = final_measurements[i];
            const bool own_clock = measurement.clock_group == final_reference_group ||
                                   final_bias_columns.count(measurement.clock_group) > 0;
            rows.push_back({(measurement.satellite_position - position).normalized(),
                            final_residuals(static_cast<int>(i)),
                            measurement.variance * spp_config_.joint_fde_noise_scale *
                                spp_config_.joint_fde_noise_scale,
                            own_clock ? measurement.clock_group : final_reference_group});
        }
        spp_utils::FaultSearch search;
        search.max_exclusions = spp_config_.joint_fde_max_exclusions;
        const std::vector<int> faulty = spp_utils::findFaultyRows(rows, search);
        if (!faulty.empty()) {
            std::vector<SPPObservation> inliers = final_observations;
            for (auto it = faulty.rbegin(); it != faulty.rend(); ++it) {
                inliers.erase(inliers.begin() + *it);
            }
            const Vector3d saved_position = estimated_position_;
            const double saved_clock_bias = receiver_clock_bias_;
            const auto saved_system_biases = system_biases_;
            const bool saved_cold_start_seed = position_is_cold_start_seed_;
            auto joint_solution = resolveWith(inliers);
            if (joint_solution.isValid()) {
                joint_solution.spp_pre_qc_measurements =
                    static_cast<int>(final_observations.size());
                joint_solution.spp_pre_qc_residual_rms_m = final_residual_rms;
                joint_solution.spp_pre_qc_max_abs_residual_m = final_max_abs_residual;
                joint_solution.spp_raim_fde_rejections += static_cast<int>(faulty.size());
                for (int i : faulty) {
                    joint_solution.spp_rejected_satellites.push_back(
                        final_observations[static_cast<std::size_t>(i)].observation.satellite);
                }
                return joint_solution;
            }
            estimated_position_ = saved_position;
            receiver_clock_bias_ = saved_clock_bias;
            system_biases_ = saved_system_biases;
            position_is_cold_start_seed_ = saved_cold_start_seed;
        }
    }

    int raim_attempts = 0;
    if (allow_qc_rejection &&
        spp_config_.enable_outlier_detection &&
        final_measurements.size() > 4U + final_bias_groups.size()) {
        const auto inlier_observations =
            detectOutliers(final_observations, final_residuals, spp_config_.outlier_threshold_sigma);
        if (inlier_observations.size() < final_observations.size() &&
            inlier_observations.size() >= 4U) {
            auto filtered_solution = resolveWith(inlier_observations);
            if (filtered_solution.isValid()) {
                filtered_solution.spp_pre_qc_measurements =
                    static_cast<int>(final_observations.size());
                filtered_solution.spp_pre_qc_residual_rms_m = final_residual_rms;
                filtered_solution.spp_pre_qc_max_abs_residual_m = final_max_abs_residual;
                filtered_solution.spp_outlier_rejections +=
                    static_cast<int>(final_observations.size() - inlier_observations.size());
                for (const auto& observation : final_observations) {
                    const auto inlier_it = std::find_if(
                        inlier_observations.begin(),
                        inlier_observations.end(),
                        [&](const SPPObservation& inlier) {
                            return inlier.observation.satellite ==
                                       observation.observation.satellite &&
                                   inlier.observation.signal ==
                                       observation.observation.signal &&
                                   inlier.ionosphere_free == observation.ionosphere_free;
                        });
                    if (inlier_it == inlier_observations.end()) {
                        filtered_solution.spp_rejected_satellites.push_back(
                            observation.observation.satellite);
                    }
                }
                return filtered_solution;
            }
        }
    }

    if (allow_qc_rejection &&
        spp_config_.enable_raim_fde &&
        final_degrees_of_freedom >= 2 &&
        std::isfinite(final_residual_rms) &&
        final_residual_rms > 0.0) {
        std::vector<double> candidate_rms(final_observations.size(),
                                          std::numeric_limits<double>::infinity());
        std::vector<PositionSolution> candidate_solutions(final_observations.size());
        std::vector<std::map<GNSSSystem, double>> candidate_system_biases(
            final_observations.size());

        const Vector3d saved_position = estimated_position_;
        const double saved_clock_bias = receiver_clock_bias_;
        const auto saved_system_biases = system_biases_;
        const bool saved_cold_start_seed = position_is_cold_start_seed_;
        // The candidate re-solves start from the converged position.
        position_is_cold_start_seed_ = false;

        // Most epochs have no candidate that could be accepted; do not solve
        // those that cannot. The fit bound needs every re-solve to keep the
        // same rows, so it is off when a gate depends on the position.
        constexpr double kElevationMaskMarginRad = 0.1 * kDegreesToRadians;
        const double configured_elevation_mask =
            spp_config_.elevation_mask_override_deg >= 0.0
                ? spp_config_.elevation_mask_override_deg
                : config_.elevation_mask;
        const double lowest_safe_elevation =
            elevationMaskRadians(configured_elevation_mask) + kElevationMaskMarginRad;
        bool same_rows = spp_config_.large_residual_exclusion_m <= 0.0 &&
                         !spp_config_.mrtklib_clas_snr_mask;
        std::vector<spp_utils::FaultTestRow> rows;
        rows.reserve(final_measurements.size());
        for (std::size_t i = 0; i < final_measurements.size(); ++i) {
            const auto& measurement = final_measurements[i];
            same_rows = same_rows && measurement.elevation > lowest_safe_elevation;
            rows.push_back({(measurement.satellite_position - position).normalized(),
                            final_residuals(static_cast<int>(i)), measurement.variance,
                            measurement.clock_group});
        }
        const auto worth_solving = spp_utils::raimFdeCandidatesToSolve(
            final_residual_rms, rows, spp_config_.raim_fde_min_rms_improvement_ratio,
            spp_config_.raim_fde_min_rms_improvement_m, same_rows);

        for (size_t excluded = 0; excluded < final_observations.size(); ++excluded) {
            if (final_observations.size() < 5U) {
                continue;
            }
            ++raim_attempts;
            if (!worth_solving[excluded]) {
                continue;
            }
            std::vector<SPPObservation> candidate_observations;
            candidate_observations.reserve(final_observations.size() - 1U);
            for (size_t i = 0; i < final_observations.size(); ++i) {
                if (i != excluded) {
                    candidate_observations.push_back(final_observations[i]);
                }
            }

            estimated_position_ = position;
            receiver_clock_bias_ = clock_bias;
            system_biases_ = saved_system_biases;
            auto candidate_solution = solvePositionLS(
                candidate_observations, nav, time, false);
            if (candidate_solution.isValid() &&
                std::isfinite(candidate_solution.residual_rms)) {
                candidate_rms[excluded] = candidate_solution.residual_rms;
                candidate_solutions[excluded] = candidate_solution;
                // Keep the exact native ISB estimates paired with the
                // candidate.  solvePositionLS() stores these in the
                // processor member, but the candidate PositionSolution does
                // not carry them itself.
                candidate_system_biases[excluded] = system_biases_;
            }
        }

        estimated_position_ = saved_position;
        receiver_clock_bias_ = saved_clock_bias;
        system_biases_ = saved_system_biases;
        position_is_cold_start_seed_ = saved_cold_start_seed;

        const int selected = spp_utils::selectRaimFdeCandidate(
            final_residual_rms,
            candidate_rms,
            spp_config_.raim_fde_min_rms_improvement_ratio,
            spp_config_.raim_fde_min_rms_improvement_m);
        if (selected >= 0) {
            auto fde_solution = candidate_solutions[static_cast<size_t>(selected)];
            fde_solution.spp_pre_qc_measurements =
                static_cast<int>(final_observations.size());
            fde_solution.spp_pre_qc_residual_rms_m = final_residual_rms;
            fde_solution.spp_pre_qc_max_abs_residual_m = final_max_abs_residual;
            fde_solution.spp_raim_fde_attempts += raim_attempts;
            fde_solution.spp_raim_fde_rejections += 1;
            fde_solution.spp_rejected_satellites.push_back(
                final_observations[static_cast<size_t>(selected)].observation.satellite);
            estimated_position_ = fde_solution.position_ecef;
            position_is_cold_start_seed_ = false;
            receiver_clock_bias_ = fde_solution.receiver_clock_bias;
            system_biases_ = candidate_system_biases[static_cast<size_t>(selected)];
            return fde_solution;
        }
    }

    solution.position_ecef = position;
    solution.receiver_clock_bias = clock_bias;
    solution.num_satellites = static_cast<int>(final_measurements.size());
    int ionosphere_free_measurements = 0;
    int precise_orbit_clock_measurements = 0;
    int ssr_orbit_clock_corrections = 0;
    int ssr_code_bias_corrections = 0;
    int ionex_corrections = 0;
    int dcb_corrections = 0;
    double ssr_orbit_meters = 0.0;
    double ssr_clock_meters = 0.0;
    double ssr_code_bias_meters = 0.0;
    double ionex_meters = 0.0;
    double dcb_meters = 0.0;
    for (const auto& measurement : final_measurements) {
        if (measurement.spp_observation.ionosphere_free) {
            ++ionosphere_free_measurements;
        }
        if (measurement.precise_orbit_clock) {
            ++precise_orbit_clock_measurements;
        }
        if (measurement.ssr_orbit_clock_applied) {
            ++ssr_orbit_clock_corrections;
            ssr_orbit_meters += std::abs(measurement.ssr_orbit_correction_m);
            ssr_clock_meters += std::abs(measurement.ssr_clock_correction_m);
        }
        if (measurement.ssr_code_bias_applied) {
            ++ssr_code_bias_corrections;
            ssr_code_bias_meters += std::abs(measurement.ssr_code_bias_m);
        }
        if (measurement.ionex_applied) {
            ++ionex_corrections;
            ionex_meters += std::abs(measurement.ionex_correction_m);
        }
        if (measurement.dcb_applied) {
            ++dcb_corrections;
            dcb_meters += std::abs(measurement.dcb_correction_m);
        }
    }
    solution.num_frequencies = ionosphere_free_measurements > 0 ? 2 : 1;
    solution.residual_rms = final_residual_rms;
    solution.spp_pre_qc_measurements = static_cast<int>(final_measurements.size());
    solution.spp_pre_qc_residual_rms_m = final_residual_rms;
    solution.spp_pre_qc_max_abs_residual_m = final_max_abs_residual;
    solution.spp_max_abs_residual_m = final_max_abs_residual;
    solution.spp_chi_square = final_chi_square;
    solution.spp_chi_square_per_dof = final_chi_square_per_dof;
    solution.spp_degrees_of_freedom = final_degrees_of_freedom;
    solution.spp_robust_weighted_measurements = robust_weighted_measurements;
    solution.spp_min_robust_weight_factor = min_robust_weight_factor;
    solution.spp_adaptive_robust_activations = adaptive_robust_activations;
    solution.spp_adaptive_robust_tail_measurements = adaptive_robust_tail_measurements;
    solution.spp_ionosphere_free_measurements = ionosphere_free_measurements;
    solution.spp_precise_orbit_clock_measurements = precise_orbit_clock_measurements;
    solution.spp_ssr_orbit_clock_corrections = ssr_orbit_clock_corrections;
    solution.spp_ssr_code_bias_corrections = ssr_code_bias_corrections;
    solution.spp_ionex_corrections = ionex_corrections;
    solution.spp_dcb_corrections = dcb_corrections;
    solution.spp_ssr_orbit_meters = ssr_orbit_meters;
    solution.spp_ssr_clock_meters = ssr_clock_meters;
    solution.spp_ssr_code_bias_meters = ssr_code_bias_meters;
    solution.spp_ionex_meters = ionex_meters;
    solution.spp_dcb_meters = dcb_meters;
    solution.spp_raim_fde_attempts = raim_attempts;

    double lat = 0.0;
    double lon = 0.0;
    double height = 0.0;
    ecef2geodetic(position, lat, lon, height);
    solution.position_geodetic = GeodeticCoord(lat, lon, height);

    // Calculate DOP from satellite geometry using final position
    if (final_sat_positions.size() >= 4) {
        MatrixXd H = calculateGeometryMatrix(position, final_sat_positions);
        calculateDOP(H, solution);
    }

    for (int i = 0; i < static_cast<int>(final_measurements.size()); ++i) {
        const auto& measurement = final_measurements[static_cast<std::size_t>(i)];
        solution.satellites_used.push_back(
            measurement.spp_observation.observation.satellite);
        solution.satellite_elevations.push_back(final_measurements[i].elevation);
        solution.satellite_residuals.push_back(final_residuals(i));
        SolutionMeasurementIdentity identity;
        identity.satellite = measurement.spp_observation.observation.satellite;
        identity.signal = measurement.spp_observation.observation.signal;
        identity.input_row_index = measurement.spp_observation.input_row_index;
        identity.secondary_input_row_index =
            measurement.spp_observation.secondary_input_row_index;
        identity.ionosphere_free = measurement.spp_observation.ionosphere_free;
        identity.clock_group = measurement.clock_group;
        identity.weight = measurement.weight;
        solution.spp_used_measurements.push_back(identity);
    }

    if (spp_config_.max_gdop > 0.0 &&
        (!std::isfinite(solution.gdop) || solution.gdop > spp_config_.max_gdop)) {
        solution.spp_gdop_gate_rejections = 1;
        solution.status = SolutionStatus::NONE;
        return solution;
    }
    if (spp_config_.max_position_sigma_m > 0.0) {
        const double position_sigma_m = std::sqrt(solution.position_covariance.trace());
        if (!std::isfinite(position_sigma_m) ||
            position_sigma_m > spp_config_.max_position_sigma_m) {
            solution.status = SolutionStatus::NONE;
            return solution;
        }
    }
    if (spp_config_.max_residual_rms > 0.0 &&
        std::isfinite(solution.residual_rms) &&
        solution.residual_rms > spp_config_.max_residual_rms) {
        solution.spp_residual_gate_rejections = 1;
        solution.status = SolutionStatus::NONE;
        return solution;
    }
    if (spp_config_.max_chi_square_per_dof > 0.0 &&
        final_degrees_of_freedom > 0 &&
        std::isfinite(solution.spp_chi_square_per_dof) &&
        solution.spp_chi_square_per_dof > spp_config_.max_chi_square_per_dof) {
        solution.spp_chi_square_gate_rejections = 1;
        solution.status = SolutionStatus::NONE;
        return solution;
    }

    // Doppler-derived velocity (docs/design.md task: neither SPP nor RTK
    // ever populated has_velocity, so the fusion processor's velocity update
    // and GNSS-course heading alignment never fired). Standard range-rate
    // least squares (spp_velocity::solveVelocity), reusing the same
    // satellite position/velocity/clock-drift already computed above for
    // the position solve -- no extra ephemeris evaluation needed. Guarded so
    // has_velocity stays false (not a zero-filled false positive) whenever
    // fewer than 4 satellites carry usable Doppler.
    {
        std::vector<spp_velocity::DopplerObservation> doppler_observations;
        doppler_observations.reserve(final_measurements.size());
        for (const auto& measurement : final_measurements) {
            if (!measurement.has_doppler) {
                continue;
            }
            spp_velocity::DopplerObservation doppler_obs;
            doppler_obs.satellite_position_ecef = measurement.satellite_position;
            doppler_obs.satellite_velocity_ecef = measurement.satellite_velocity;
            doppler_obs.satellite_clock_drift = measurement.satellite_clock_drift;
            doppler_obs.doppler_hz = measurement.doppler_hz;
            doppler_obs.frequency_hz = measurement.signal_frequency_hz;
            doppler_obs.elevation_rad = measurement.elevation;
            doppler_observations.push_back(doppler_obs);
        }

        const auto velocity_result =
            spp_velocity::solveVelocity(doppler_observations, position);
        if (velocity_result.ok) {
            solution.velocity_ecef = velocity_result.velocity_ecef;
            solution.velocity_covariance = velocity_result.velocity_covariance;
            solution.has_velocity = true;
            solution.receiver_clock_drift = velocity_result.receiver_clock_drift;
        }
    }

    estimated_position_ = position;
    position_is_cold_start_seed_ = false;
    receiver_clock_bias_ = clock_bias;
    system_biases_ = bias_estimates;
    return solution;
}

std::vector<SPPProcessor::SPPObservation> SPPProcessor::detectOutliers(
    const std::vector<SPPObservation>& observations,
    const VectorXd& residuals,
    double threshold_sigma) const {
    if (observations.size() != static_cast<size_t>(residuals.size()) ||
        observations.size() <= 4U ||
        !std::isfinite(threshold_sigma) ||
        threshold_sigma <= 0.0) {
        return observations;
    }

    std::vector<double> residual_values;
    residual_values.reserve(observations.size());
    for (int i = 0; i < residuals.size(); ++i) {
        residual_values.push_back(residuals(i));
    }
    const auto inlier_mask = spp_utils::calculateResidualInlierMask(
        residual_values, threshold_sigma, std::max(1.0, spp_config_.pseudorange_sigma));

    std::vector<SPPObservation> inliers;
    inliers.reserve(observations.size());
    for (size_t i = 0; i < observations.size(); ++i) {
        if (i < inlier_mask.size() && inlier_mask[i]) {
            inliers.push_back(observations[i]);
        }
    }

    return inliers.size() >= 4U ? inliers : observations;
}

std::vector<SPPProcessor::SPPObservation> SPPProcessor::validateObservations(
    const ObservationData& obs,
    const NavigationData& nav,
    const GNSSTime& time,
    PreprocessDiagnostics* diagnostics) const {
    std::vector<SPPObservation> valid_obs;
    std::map<SatelliteId, std::vector<Observation>> observations_by_satellite;
    if (diagnostics != nullptr) {
        diagnostics->ionosphere_free_rows_expanded =
            spp_config_.use_ionosphere_free_combination;
    }

    std::set<std::size_t> assigned_source_rows;
    const auto sourceIndexFor = [&obs, &assigned_source_rows](
                                    const Observation& candidate) {
        for (std::size_t i = 0; i < obs.observations.size(); ++i) {
            const auto& source = obs.observations[i];
            if (assigned_source_rows.find(i) != assigned_source_rows.end()) {
                continue;
            }
            if (source.satellite == candidate.satellite &&
                source.signal == candidate.signal &&
                source.pseudorange == candidate.pseudorange &&
                source.snr == candidate.snr &&
                (candidate.raw_row_index ==
                     std::numeric_limits<std::size_t>::max() ||
                 source.raw_row_index == candidate.raw_row_index)) {
                assigned_source_rows.insert(i);
                return i;
            }
        }
        return std::numeric_limits<std::size_t>::max();
    };

    for (std::size_t input_row_index = 0;
         input_row_index < obs.observations.size(); ++input_row_index) {
        const auto& observation = obs.observations[input_row_index];
        if (!spp_config_.use_multi_constellation &&
            observation.satellite.system != GNSSSystem::GPS) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "unsupported-system");
            continue;
        }

        if (spp_config_.use_ionosphere_free_combination) {
            if (!isSPPSystemEnabled(observation.satellite.system, spp_config_)) {
                markPreprocessRow(diagnostics, input_row_index, false,
                                  "unsupported-system");
                continue;
            }
            if (!isCandidateSPPSignal(observation, spp_config_)) {
                markPreprocessRow(diagnostics, input_row_index, false,
                                  "unsupported-signal");
                continue;
            }
        } else {
            if (!isSPPSystemEnabled(observation.satellite.system, spp_config_)) {
                markPreprocessRow(diagnostics, input_row_index, false,
                                  "unsupported-system");
                continue;
            }
            if (!isPrimarySPPSignal(observation, spp_config_)) {
                markPreprocessRow(diagnostics, input_row_index, false,
                                  "unsupported-signal");
                continue;
            }
        }

        // Check observation validity first
        if (!observation.valid || !observation.has_pseudorange || observation.pseudorange <= 0.0 ||
            !std::isfinite(observation.pseudorange)) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "invalid-pseudorange");
            continue;
        }

        // BeiDou GEO handling still needs tighter validation than the current
        // broadcast model provides. Keep MEO/IGSO enabled and gate GEO for now.
        if (signal_policy::isBeiDouGeoSatellite(observation.satellite)) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "beidou-geostationary");
            continue;
        }

        // Estimate transmission time to check for ephemeris validity
        double travel_time = observation.pseudorange / constants::SPEED_OF_LIGHT;
        GNSSTime tx_time = time - travel_time;

        // Check if ephemeris is available at the estimated transmission time
        const Ephemeris* eph = nav.getEphemeris(observation.satellite, tx_time);
        if (eph == nullptr) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "missing-ephemeris");
            continue;
        }

        // Exclude satellites broadcasting an unhealthy status, mirroring RTKLIB
        // satexclude(). QZSS masks its LEX (L6) signal-health bit (bit 0), which
        // does not affect L1/L2/L5 positioning; any other set health bit, or any
        // nonzero health on the remaining systems, excludes the satellite. The
        // MIZU BRDC nav carries unhealthy R11/R26/R27, E14/E18 and several BDS
        // GEO/IGSO; including them drove the SPP solution kilometers off.
        if (!ephemerisHealthy(*eph, observation.satellite.system)) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "unhealthy-satellite");
            continue;
        }

        // Check SNR threshold
        if (observation.snr < config_.snr_mask) {
            markPreprocessRow(diagnostics, input_row_index, false,
                              "snr-below-mask");
            continue;
        }

        if (!spp_config_.use_ionosphere_free_combination) {
            SPPObservation entry;
            entry.observation = observation;
            entry.input_row_index = input_row_index;
            entry.primary_signal = observation.signal;
            valid_obs.push_back(entry);
            continue;
        }

        observations_by_satellite[observation.satellite].push_back(observation);
    }

    if (!spp_config_.use_ionosphere_free_combination) {
        return valid_obs;
    }

    for (const auto& [satellite, satellite_observations] : observations_by_satellite) {
        const Observation* primary = selectBestObservation(satellite_observations, true);
        if (primary == nullptr) {
            continue;
        }

        const Observation* secondary = selectBestObservation(satellite_observations, false);
        if (spp_config_.mrtklib_iflc_code_bias &&
            satellite.system == GNSSSystem::GPS) {
            // MRTKLIB prange(IFLC) consumes GPS P[1] (L2) even when an L5
            // code is present in P[2].  Do not substitute L5 for a missing
            // L2 code in the literal CLAS pntpos seed.
            secondary = nullptr;
            for (const auto& candidate : satellite_observations) {
                if (candidate.pseudorange_observation_type == "C2W") {
                    secondary = &candidate;
                    break;
                }
            }
        } else if (spp_config_.mrtklib_iflc_code_bias &&
                   satellite.system == GNSSSystem::QZSS) {
            // With nf=3, MRTKLIB's RINEX slot assignment places QZSS C5Q in
            // P[1]; prange(IFLC) therefore combines L1/L5, not L1/L2.
            secondary = nullptr;
            for (const auto& candidate : satellite_observations) {
                if (candidate.signal == SignalType::QZS_L5) {
                    secondary = &candidate;
                    break;
                }
            }
        }
        if (secondary != nullptr) {
            const double travel_time = primary->pseudorange / constants::SPEED_OF_LIGHT;
            const GNSSTime tx_time = time - travel_time;
            const Ephemeris* eph = nav.getEphemeris(satellite, tx_time);
            const double f1 = signalFrequencyHz(primary->signal, eph);
            const double f2 = signalFrequencyHz(secondary->signal, eph);
            if (f1 > 0.0 && f2 > 0.0 && std::abs(f1 - f2) >= 1.0) {
                const auto coefficients = spp_utils::ionosphereFreeCoefficients(f1, f2);
                SPPObservation entry;
                entry.observation = *primary;
                entry.input_row_index = sourceIndexFor(*primary);
                entry.secondary_input_row_index = sourceIndexFor(*secondary);
                entry.transmit_pseudorange = primary->pseudorange;
                entry.observation.pseudorange = spp_utils::calculateIonosphereFreePseudorange(
                    primary->pseudorange, secondary->pseudorange, f1, f2);
                entry.observation.snr = combinedSnr(primary->snr, secondary->snr);
                entry.ionosphere_free = true;
                entry.primary_signal = primary->signal;
                entry.secondary_signal = secondary->signal;
                entry.primary_coeff = coefficients.first;
                entry.secondary_coeff = coefficients.second;
                entry.variance_scale =
                    coefficients.first * coefficients.first +
                    coefficients.second * coefficients.second;
                valid_obs.push_back(entry);
                continue;
            }
        }

        // MRTKLIB prange(IFLC) returns zero when either P[0] or P[1] is
        // absent.  Native historically fell through to a single-frequency
        // observation here, changing the pntpos satellite set precisely at
        // urban missing-code epochs and shifting the maxdiffp/reset seed.
        // mrtklib_iflc_code_bias is enabled only for the literal CLAS SPP
        // seed, so preserve the general SPP fallback outside that path.
        if (spp_config_.mrtklib_iflc_code_bias) {
            continue;
        }

        SPPObservation entry;
        entry.observation = *primary;
        entry.input_row_index = sourceIndexFor(*primary);
        entry.transmit_pseudorange = primary->pseudorange;
        entry.primary_signal = primary->signal;
        valid_obs.push_back(entry);
    }

    return valid_obs;
}

bool SPPProcessor::initializePosition(const std::vector<SPPObservation>& observations,
                                    const NavigationData& nav,
                                    const GNSSTime& time) {
    // Simple initialization - use first satellite position as rough estimate
    if (!observations.empty()) {
        auto sat_states = calculateSatelliteStates(observations, nav, time);

        if (!sat_states.empty()) {
            estimated_position_ = sat_states.begin()->second.position;
            estimated_position_ *= 0.9; // Move closer to Earth center
            return true;
        }
    }
    return false;
}

std::map<SatelliteId, SPPProcessor::SatelliteState> SPPProcessor::calculateSatelliteStates(
    const std::vector<SPPObservation>& observations,
    const NavigationData& nav,
    const GNSSTime& time) const {

    std::map<SatelliteId, SatelliteState> states;

    for (const auto& spp_obs : observations) {
        const Observation& obs = spp_obs.observation;
        SatelliteState state;

        // Estimate signal travel time and calculate transmission time
        double travel_time = obs.pseudorange / constants::SPEED_OF_LIGHT;
        GNSSTime tx_time = time - travel_time;
        int ssr_orbit_iode = -1;
        Vector3d ssr_orbit_correction = Vector3d::Zero();
        double ssr_clock_correction_m = 0.0;
        const bool ssr_enabled =
            spp_config_.use_ssr_corrections && ssr_products_loaded_;
        const bool ssr_ok = ssr_enabled &&
            ssr_products_.interpolateCorrection(
                obs.satellite,
                time,
                ssr_orbit_correction,
                ssr_clock_correction_m,
                nullptr,
                nullptr,
                nullptr,
                nullptr,
                nullptr,
                nullptr,
                nullptr,
                0,
                &ssr_orbit_iode);

        if (spp_config_.use_precise_products && precise_products_loaded_) {
            // Precise products loaded: use them or drop the satellite (no
            // broadcast fallback; see buildMeasurements()).
            bool precise_clock_available = false;
            state.valid = precise_products_.interpolateOrbitClock(
                              obs.satellite,
                              time,
                              state.position,
                              state.velocity,
                              state.clock_bias,
                              state.clock_drift,
                              &precise_clock_available) &&
                precise_clock_available;
            state.precise_orbit_clock = state.valid;
            if (state.valid) {
                states[obs.satellite] = state;
            }
            continue;
        }

        // First: get satellite clock at approximate tx time
        state.valid = nav.calculateSatelliteState(
            obs.satellite, tx_time, state.position, state.velocity,
            state.clock_bias, state.clock_drift, ssr_orbit_iode);
        if (state.valid) {
            // Correct tx time for satellite clock bias
            tx_time = tx_time - state.clock_bias;
            // Recompute at corrected tx time
            state.valid = nav.calculateSatelliteState(
                obs.satellite, tx_time, state.position, state.velocity,
                state.clock_bias, state.clock_drift, ssr_orbit_iode);
            if (state.valid && ssr_ok) {
                if (ssr_products_.orbitCorrectionsAreRac()) {
                    ssr_orbit_correction =
                        ppp_utils::ssrRacToEcef(
                            state.position, state.velocity, ssr_orbit_correction);
                }
                if (ssr_orbit_correction.allFinite() &&
                    std::isfinite(ssr_clock_correction_m)) {
                    state.position += ssr_orbit_correction;
                    state.clock_bias += ssr_clock_correction_m /
                                        constants::SPEED_OF_LIGHT;
                    state.ssr_orbit_clock =
                        ssr_orbit_correction.norm() > 0.0 ||
                        std::abs(ssr_clock_correction_m) > 0.0;
                }
            }
        }
        states[obs.satellite] = state;
    }

    return states;
}

double SPPProcessor::calculatePredictedRange(const Vector3d& receiver_pos,
                                           const Vector3d& satellite_pos,
                                           double receiver_clock_bias_m,
                                           double satellite_clock_bias_s) const {
    double geometric_range = (satellite_pos - receiver_pos).norm();
    // receiver_clock_bias_m is in meters, satellite_clock_bias is in seconds
    double clock_correction = receiver_clock_bias_m - satellite_clock_bias_s * constants::SPEED_OF_LIGHT;
    return geometric_range + clock_correction;
}

MatrixXd SPPProcessor::calculateGeometryMatrix(const Vector3d& receiver_pos,
                                             const std::vector<Vector3d>& satellite_positions) const {
    int n_sats = satellite_positions.size();
    MatrixXd H(n_sats, 4);

    for (int i = 0; i < n_sats; ++i) {
        Vector3d los = (satellite_positions[i] - receiver_pos).normalized();
        H(i, 0) = -los(0);
        H(i, 1) = -los(1);
        H(i, 2) = -los(2);
        H(i, 3) = 1.0;
    }

    return H;
}

void SPPProcessor::calculateDOP(const MatrixXd& geometry_matrix, PositionSolution& solution) const {
    MatrixXd Q = (geometry_matrix.transpose() * geometry_matrix).inverse();

    solution.gdop = std::sqrt(Q.trace());
    solution.pdop = std::sqrt(Q(0,0) + Q(1,1) + Q(2,2));
    solution.hdop = std::sqrt(Q(0,0) + Q(1,1));
    solution.vdop = std::sqrt(Q(2,2));
}

void SPPProcessor::updateStatistics(double processing_time_ms, bool success) const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    total_epochs_processed_++;
    total_processing_time_ms_ += processing_time_ms;
    if (success) {
        successful_solutions_++;
    }
}

// Utility functions
namespace spp_utils {

double mrtklibClasSnrThresholdDbHz(double elevation_rad) {
    constexpr double kMaskDbHz[] = {
        10.0, 10.0, 10.0, 10.0, 30.0, 30.0, 30.0, 30.0, 30.0};
    double interpolation =
        (elevation_rad / kDegreesToRadians + 5.0) / 10.0;
    const int index = static_cast<int>(std::floor(interpolation));
    interpolation -= static_cast<double>(index);
    if (index < 1) return kMaskDbHz[0];
    if (index > 8) return kMaskDbHz[8];
    return (1.0 - interpolation) * kMaskDbHz[index - 1] +
           interpolation * kMaskDbHz[index];
}

double calculateElevation(const Vector3d& receiver_pos, const Vector3d& satellite_pos) {
    Vector3d los = satellite_pos - receiver_pos;
    Vector3d up = receiver_pos.normalized();
    return std::asin(los.dot(up) / los.norm());
}

double calculateAzimuth(const Vector3d& receiver_pos, const Vector3d& satellite_pos) {
    // Simplified azimuth calculation
    Vector3d los = satellite_pos - receiver_pos;
    return std::atan2(los(1), los(0));
}

GeodeticCoord ecefToGeodetic(const Vector3d& ecef_pos) {
    double lat, lon, h;
    ecef2geodetic(ecef_pos, lat, lon, h);
    return GeodeticCoord(lat, lon, h);
}

Vector3d geodeticToEcef(const GeodeticCoord& geodetic_pos) {
    return geodetic2ecef(geodetic_pos.latitude, geodetic_pos.longitude, geodetic_pos.height);
}

double calculatePseudorangeVariance(const MeasurementVarianceInputs& inputs) {
    const double base_sigma = std::max(0.1, inputs.pseudorange_sigma_m);
    double sin_el = std::sin(inputs.elevation_rad);
    if (!std::isfinite(sin_el) || sin_el < 0.1) {
        sin_el = 0.1;
    }

    double code_sigma = base_sigma / sin_el;
    const double snr_reference =
        std::isfinite(inputs.snr_reference_dbhz) && inputs.snr_reference_dbhz > 0.0
            ? inputs.snr_reference_dbhz
            : 45.0;
    if (std::isfinite(inputs.snr_dbhz) &&
        inputs.snr_dbhz > 0.0 &&
        inputs.snr_dbhz < snr_reference) {
        const double snr_scale =
            std::pow(10.0, (snr_reference - inputs.snr_dbhz) / 20.0);
        code_sigma *= std::clamp(snr_scale, 1.0, 4.0);
    }

    double variance = code_sigma * code_sigma;

    if (inputs.ionosphere_corrected) {
        const double scale =
            std::isfinite(inputs.ionosphere_sigma_scale) && inputs.ionosphere_sigma_scale >= 0.0
                ? inputs.ionosphere_sigma_scale
                : 0.5;
        const double iono_sigma =
            std::clamp(std::abs(inputs.ionosphere_delay_m) * scale, 0.25, 8.0);
        variance += iono_sigma * iono_sigma;
    } else {
        const double iono_sigma = 2.5 / sin_el;
        variance += iono_sigma * iono_sigma;
    }

    if (inputs.troposphere_corrected) {
        const double scale =
            std::isfinite(inputs.troposphere_sigma_scale) && inputs.troposphere_sigma_scale >= 0.0
                ? inputs.troposphere_sigma_scale
                : 0.1;
        const double trop_sigma =
            std::clamp(std::abs(inputs.troposphere_delay_m) * scale, 0.05, 3.0);
        variance += trop_sigma * trop_sigma;
    } else {
        const double trop_sigma = 0.5 / sin_el;
        variance += trop_sigma * trop_sigma;
    }

    return std::isfinite(variance) && variance > 0.0 ? variance : base_sigma * base_sigma;
}

std::pair<double, double> ionosphereFreeCoefficients(double f1_hz, double f2_hz) {
    const double denom = f1_hz * f1_hz - f2_hz * f2_hz;
    if (!std::isfinite(denom) || std::abs(denom) < 1.0) {
        return {1.0, 0.0};
    }
    return {
        (f1_hz * f1_hz) / denom,
        -(f2_hz * f2_hz) / denom,
    };
}

double calculateIonosphereFreePseudorange(double p1_m,
                                          double p2_m,
                                          double f1_hz,
                                          double f2_hz) {
    const auto coefficients = ionosphereFreeCoefficients(f1_hz, f2_hz);
    return coefficients.first * p1_m + coefficients.second * p2_m;
}

std::vector<bool> calculateResidualInlierMask(const std::vector<double>& residuals,
                                              double threshold_sigma,
                                              double sigma_floor) {
    std::vector<bool> inlier_mask(residuals.size(), true);
    if (residuals.size() <= 4U ||
        !std::isfinite(threshold_sigma) ||
        threshold_sigma <= 0.0) {
        return inlier_mask;
    }

    if (!std::isfinite(sigma_floor) || sigma_floor <= 0.0) {
        sigma_floor = 1.0;
    }

    std::vector<double> finite_residuals;
    finite_residuals.reserve(residuals.size());
    for (double residual : residuals) {
        if (std::isfinite(residual)) {
            finite_residuals.push_back(residual);
        }
    }
    if (finite_residuals.size() <= 4U) {
        return inlier_mask;
    }

    const double center = median(finite_residuals);
    std::vector<double> deviations;
    deviations.reserve(finite_residuals.size());
    for (double residual : finite_residuals) {
        deviations.push_back(std::abs(residual - center));
    }

    const double mad_sigma = 1.4826 * median(deviations);
    double sigma = std::max(mad_sigma, sigma_floor);
    if (!std::isfinite(sigma) || sigma <= 0.0) {
        double sum_sq = 0.0;
        for (double residual : finite_residuals) {
            const double centered = residual - center;
            sum_sq += centered * centered;
        }
        sigma = std::sqrt(sum_sq / static_cast<double>(finite_residuals.size()));
    }
    if (!std::isfinite(sigma) || sigma <= 0.0) {
        return inlier_mask;
    }

    const double threshold = threshold_sigma * sigma;
    for (size_t i = 0; i < residuals.size(); ++i) {
        const double residual = residuals[i];
        inlier_mask[i] = std::isfinite(residual) && std::abs(residual - center) <= threshold;
    }

    size_t inlier_count = 0;
    for (bool is_inlier : inlier_mask) {
        if (is_inlier) {
            ++inlier_count;
        }
    }
    return inlier_count >= 4U ? inlier_mask : std::vector<bool>(residuals.size(), true);
}

namespace {

double requiredRaimFdeImprovement(double baseline_rms,
                                  double min_improvement_ratio,
                                  double min_improvement_m) {
    if (!std::isfinite(min_improvement_ratio) || min_improvement_ratio < 0.0) {
        min_improvement_ratio = 0.0;
    }
    if (!std::isfinite(min_improvement_m) || min_improvement_m < 0.0) {
        min_improvement_m = 0.0;
    }
    return std::max(min_improvement_m, baseline_rms * min_improvement_ratio);
}

}  // namespace

int selectRaimFdeCandidate(double baseline_rms,
                           const std::vector<double>& candidate_rms_values,
                           double min_improvement_ratio,
                           double min_improvement_m) {
    if (!std::isfinite(baseline_rms) || baseline_rms <= 0.0 ||
        candidate_rms_values.empty()) {
        return -1;
    }

    int best_index = -1;
    double best_rms = baseline_rms;
    for (size_t i = 0; i < candidate_rms_values.size(); ++i) {
        const double candidate_rms = candidate_rms_values[i];
        if (std::isfinite(candidate_rms) && candidate_rms < best_rms) {
            best_rms = candidate_rms;
            best_index = static_cast<int>(i);
        }
    }
    if (best_index < 0) {
        return -1;
    }

    const double improvement = baseline_rms - best_rms;
    return improvement >= requiredRaimFdeImprovement(baseline_rms, min_improvement_ratio,
                                                     min_improvement_m)
               ? best_index
               : -1;
}

std::vector<bool> raimFdeCandidatesToSolve(double baseline_rms,
                                           const std::vector<FaultTestRow>& rows,
                                           double min_improvement_ratio,
                                           double min_improvement_m,
                                           bool use_fit_bound) {
    // An RMS is not negative, so no candidate improves by more than the
    // baseline itself.
    const double largest_accepted_rms =
        baseline_rms - requiredRaimFdeImprovement(baseline_rms, min_improvement_ratio,
                                                  min_improvement_m);
    if (!(largest_accepted_rms >= 0.0)) {
        return std::vector<bool>(rows.size(), false);
    }
    std::vector<bool> solve(rows.size(), true);
    // Beyond this the re-solve can move far enough for the linearization, and
    // the atmosphere corrections that follow the position, to matter.
    constexpr double kMaxBaselineRmsM = 1000.0;
    if (!use_fit_bound || rows.size() < 2U || baseline_rms > kMaxBaselineRmsM) {
        return solve;
    }

    // One clock per group. The solver has at most these unknowns, so its fit
    // is no better than this one.
    std::map<GNSSSystem, int> clock_columns;
    for (const auto& row : rows) {
        clock_columns.emplace(row.clock_group, 3 + static_cast<int>(clock_columns.size()));
    }
    const int n = static_cast<int>(rows.size());
    const int unknowns = 3 + static_cast<int>(clock_columns.size());
    MatrixXd design = MatrixXd::Zero(n, unknowns);
    VectorXd residuals(n);
    for (int i = 0; i < n; ++i) {
        const auto& row = rows[static_cast<std::size_t>(i)];
        design.row(i).head<3>() = -row.los.transpose();
        design(i, clock_columns[row.clock_group]) = 1.0;
        residuals(i) = row.residual_m;
    }
    const MatrixXd normal = design.transpose() * design;
    const Eigen::LDLT<MatrixXd> factor(normal);
    constexpr double kMinReciprocalCondition = 1e-6;
    if (!design.allFinite() || !residuals.allFinite() || factor.info() != Eigen::Success ||
        !factor.isPositive() || !(factor.rcond() > kMinReciprocalCondition)) {
        return solve;
    }
    const VectorXd fit_residuals =
        residuals - design * factor.solve(design.transpose() * residuals);
    const double fit_sum_sq = fit_residuals.squaredNorm();
    const double limit = largest_accepted_rms + 0.05 + 0.02 * baseline_rms;
    // A row the others barely determine leaves them a poor geometry.
    constexpr double kMinRedundancy = 1e-2;
    for (int i = 0; i < n; ++i) {
        const VectorXd row = design.row(i).transpose();
        const double redundancy = 1.0 - row.dot(factor.solve(row));
        if (!(redundancy > kMinRedundancy)) {
            continue;
        }
        const double sum_sq =
            fit_sum_sq - fit_residuals(i) * fit_residuals(i) / redundancy;
        const double rms = std::sqrt(std::max(0.0, sum_sq) / static_cast<double>(n - 1));
        solve[static_cast<std::size_t>(i)] = !(rms > limit);
    }
    return solve;
}

} // namespace spp_utils

std::pair<PositionSolution, std::vector<SPPProcessor::CorrectedMeasurement>>
SPPProcessor::preprocessEpoch(const ObservationData& obs,
                              const NavigationData& nav,
                              PreprocessDiagnostics* diagnostics) {
    initializePreprocessDiagnostics(obs, diagnostics);

    // Run normal SPP processing
    auto solution = processEpoch(obs, nav);

    // Re-run measurement construction to extract corrected pseudoranges
    std::vector<CorrectedMeasurement> result;
    auto valid_obs = validateObservations(obs, nav, obs.time, diagnostics);
    if (valid_obs.empty()) {
        finalizePreprocessDiagnostics(diagnostics);
        return {solution, result};
    }

    const auto markRejected = [diagnostics](const SPPObservation& observation,
                                             const char* reason) {
        markPreprocessRow(diagnostics, observation.input_row_index, false, reason);
        markPreprocessRow(diagnostics,
                          observation.secondary_input_row_index,
                          false,
                          reason);
    };
    const auto markAccepted = [diagnostics](const SPPObservation& observation) {
        markPreprocessRow(diagnostics, observation.input_row_index, true,
                          "accepted");
        markPreprocessRow(diagnostics,
                          observation.secondary_input_row_index,
                          true,
                          "accepted");
    };

    auto sat_states = calculateSatelliteStates(valid_obs, nav, obs.time);
    Vector3d position = estimated_position_;

    for (const auto& spp_obs : valid_obs) {
        const Observation& o = spp_obs.observation;
        auto it = sat_states.find(o.satellite);
        if (it == sat_states.end() || !it->second.valid) {
            markRejected(spp_obs, "satellite-state-unavailable");
            continue;
        }

        const auto& st = it->second;
        Vector3d sat_position = st.position;
        double sat_clk = st.clock_bias;

        // Signal travel time and Earth rotation correction (Sagnac)
        double range_approx = (sat_position - position).norm();
        double travel_time = range_approx / constants::SPEED_OF_LIGHT;
        if (st.precise_orbit_clock) {
            sat_position -= st.velocity * travel_time;
            sat_clk -= st.clock_drift * travel_time;
            sat_clk += preciseClockRelativisticCorrection(sat_position, st.velocity);
            range_approx = (sat_position - position).norm();
            travel_time = range_approx / constants::SPEED_OF_LIGHT;
        }
        double angle = constants::OMEGA_E * travel_time;
        double cos_a = std::cos(angle), sin_a = std::sin(angle);
        Vector3d corrected_sat_pos(
            sat_position.x() * cos_a + sat_position.y() * sin_a,
           -sat_position.x() * sin_a + sat_position.y() * cos_a,
            sat_position.z());

        // Geometry
        auto geom = nav.calculateGeometry(position, corrected_sat_pos);
        const double configured_elevation_mask =
            spp_config_.elevation_mask_override_deg >= 0.0
                ? spp_config_.elevation_mask_override_deg
                : config_.elevation_mask;
        if (geom.elevation < elevationMaskRadians(configured_elevation_mask)) {
            markRejected(spp_obs, "below-elevation-mask");
            continue;
        }

        // Receiver LLH for atmospheric models
        auto rcv_geo = spp_utils::ecefToGeodetic(position);
        double rcv_lat = rcv_geo.latitude;
        double rcv_lon = rcv_geo.longitude;

        // Troposphere
        double trop_delay = 0.0;
        const bool trop_corrected =
            spp_config_.apply_atmospheric_corrections && config_.use_troposphere_model;
        if (trop_corrected) {
            trop_delay = models::tropDelaySaastamoinen(position, geom.elevation);
        }

        // Ionosphere
        double iono_delay = 0.0;
        const auto* eph = nav.getEphemeris(o.satellite, obs.time);
        bool iono_corrected = false;
        if (spp_obs.ionosphere_free) {
            iono_corrected = true;
        } else if (spp_config_.apply_atmospheric_corrections &&
            config_.use_ionosphere_model &&
            spp_config_.use_ionex_corrections &&
            ionex_products_loaded_) {
            double ipp_lat_deg = 0.0;
            double ipp_lon_deg = 0.0;
            double mapping_factor = 0.0;
            double vertical_tecu = 0.0;
            if (ionexPiercePointAndMapping(
                    ionex_products_,
                    position,
                    geom.azimuth,
                    geom.elevation,
                    ipp_lat_deg,
                    ipp_lon_deg,
                    mapping_factor) &&
                ionex_products_.interpolateTecu(
                    obs.time, ipp_lat_deg, ipp_lon_deg, vertical_tecu, nullptr)) {
                iono_delay = ionosphereDelayMetersFromTecu(
                    o.signal, eph, mapping_factor * vertical_tecu);
                if (std::isfinite(iono_delay) && std::abs(iono_delay) > 0.0) {
                    iono_corrected = true;
                } else {
                    iono_delay = 0.0;
                }
            }
        }
        if (!iono_corrected &&
            spp_config_.apply_atmospheric_corrections &&
            config_.use_ionosphere_model &&
            nav.ionosphere_model.valid) {
            iono_delay = models::ionoDelayKlobuchar(
                rcv_lat, rcv_lon, geom.azimuth, geom.elevation,
                obs.time.tow,
                nav.ionosphere_model.alpha,
                nav.ionosphere_model.beta);
            double signal_frequency = eph ? signalFrequencyHz(o.signal, eph) : 0.0;
            if (signal_frequency > 0.0) {
                double freq_scale = constants::GPS_L1_FREQ / signal_frequency;
                iono_delay *= freq_scale * freq_scale;
            }
            iono_corrected = true;
        }

        double ssr_code_bias_m = 0.0;
        bool ssr_code_bias_applied = false;
        if (spp_config_.use_ssr_corrections && ssr_products_loaded_) {
            Vector3d ssr_orbit_correction = Vector3d::Zero();
            double ssr_clock_correction_m = 0.0;
            std::map<uint8_t, double> ssr_code_biases;
            if (ssr_products_.interpolateCorrection(
                    o.satellite,
                    obs.time,
                    ssr_orbit_correction,
                    ssr_clock_correction_m,
                    nullptr,
                    &ssr_code_biases)) {
                ssr_code_bias_m = observationSsrCodeBiasMeters(
                    o.satellite.system,
                    spp_obs.primary_signal,
                    spp_obs.secondary_signal,
                    spp_obs.ionosphere_free,
                    spp_obs.primary_coeff,
                    spp_obs.secondary_coeff,
                    ssr_code_biases);
                ssr_code_bias_applied =
                    std::isfinite(ssr_code_bias_m) && std::abs(ssr_code_bias_m) > 0.0;
                if (!std::isfinite(ssr_code_bias_m)) {
                    ssr_code_bias_m = 0.0;
                    ssr_code_bias_applied = false;
                }
            }
        }

        double dcb_bias_m = 0.0;
        if (!ssr_code_bias_applied &&
            spp_config_.use_dcb_corrections &&
            dcb_products_loaded_) {
            dcb_bias_m = observationDcbBiasMeters(
                dcb_products_,
                obs.time,
                o.satellite,
                spp_obs.primary_signal,
                spp_obs.secondary_signal,
                spp_obs.ionosphere_free,
                spp_obs.primary_coeff,
                spp_obs.secondary_coeff);
            if (!std::isfinite(dcb_bias_m)) {
                dcb_bias_m = 0.0;
            }
        }

        double group_delay =
            (eph && !spp_config_.use_official_no_explicit_code_bias)
                ? groupDelayCorrectionMeters(
                      o, *eph, spp_config_.use_signal_specific_galileo_group_delay)
                : 0.0;
        if (eph && spp_obs.ionosphere_free) {
            Observation primary_obs = o;
            primary_obs.signal = spp_obs.primary_signal;
            Observation secondary_obs = o;
            secondary_obs.signal = spp_obs.secondary_signal;
            group_delay =
                spp_config_.use_official_no_explicit_code_bias
                    ? 0.0
                    : spp_obs.primary_coeff * groupDelayCorrectionMeters(
                          primary_obs, *eph,
                          spp_config_.use_signal_specific_galileo_group_delay) +
                          spp_obs.secondary_coeff * groupDelayCorrectionMeters(
                              secondary_obs, *eph,
                              spp_config_.use_signal_specific_galileo_group_delay);
            if (iflcGroupDelayUsesGamma(spp_config_, o.satellite.system)) {
                group_delay = gpsQzssIflcGroupDelayMeters(
                    *eph, spp_obs.primary_signal, spp_obs.secondary_signal,
                    spp_obs.primary_coeff, spp_obs.secondary_coeff, group_delay);
            }
        }

        double corrected_pr = o.pseudorange
                              + sat_clk * constants::SPEED_OF_LIGHT
                              - trop_delay
                              - iono_delay
                              - group_delay
                              - ssr_code_bias_m
                              - dcb_bias_m;

        double sin_el = std::sin(geom.elevation);
        if (sin_el < 0.1) sin_el = 0.1;

        double variance = spp_config_.pseudorange_sigma * spp_config_.pseudorange_sigma /
                          (sin_el * sin_el);
        if (spp_config_.use_variance_model) {
            spp_utils::MeasurementVarianceInputs variance_inputs;
            variance_inputs.elevation_rad = geom.elevation;
            variance_inputs.snr_dbhz = o.snr;
            variance_inputs.pseudorange_sigma_m = spp_config_.pseudorange_sigma;
            variance_inputs.ionosphere_delay_m = iono_delay;
            variance_inputs.troposphere_delay_m = trop_delay;
            variance_inputs.ionosphere_corrected = iono_corrected;
            variance_inputs.troposphere_corrected = trop_corrected;
            variance_inputs.snr_reference_dbhz = spp_config_.snr_reference_dbhz;
            variance_inputs.ionosphere_sigma_scale = spp_config_.ionosphere_sigma_scale;
            variance_inputs.troposphere_sigma_scale = spp_config_.troposphere_sigma_scale;
            variance = spp_utils::calculatePseudorangeVariance(variance_inputs);
        }
        variance *= std::max(1.0, spp_obs.variance_scale);
        if (!std::isfinite(variance) || variance <= 0.0) {
            markRejected(spp_obs, "invalid-correction-variance");
            continue;
        }

        int sys_id = 0;
        switch (o.satellite.system) {
            case GNSSSystem::GPS:     sys_id = 0; break;
            case GNSSSystem::GLONASS: sys_id = 1; break;
            case GNSSSystem::Galileo: sys_id = 2; break;
            case GNSSSystem::BeiDou:  sys_id = 3; break;
            case GNSSSystem::QZSS:    sys_id = 4; break;
            default:
                markRejected(spp_obs, "unsupported-output-system");
                continue;
        }

        CorrectedMeasurement cm;
        cm.identity.satellite = o.satellite;
        cm.identity.signal = o.signal;
        cm.identity.input_row_index = spp_obs.input_row_index;
        cm.identity.secondary_input_row_index =
            spp_obs.secondary_input_row_index;
        cm.identity.ionosphere_free = spp_obs.ionosphere_free;
        cm.satellite_ecef = {corrected_sat_pos.x(), corrected_sat_pos.y(), corrected_sat_pos.z()};
        cm.corrected_pseudorange = corrected_pr;
        cm.weight = 1.0 / variance;
        cm.variance = variance;
        cm.elevation = geom.elevation;
        cm.system_id = sys_id;
        cm.clock_group =
            spp_config_.mrtklib_iflc_code_bias &&
                    o.satellite.system == GNSSSystem::QZSS
                ? GNSSSystem::QZSS
                : clockBiasGroup(o.satellite.system);
        cm.identity.clock_group = cm.clock_group;
        cm.identity.weight = cm.weight;
        cm.ionosphere_free = spp_obs.ionosphere_free;
        cm.snr = o.snr;
        cm.carrier_frequency_hz =
            o.has_source_carrier_frequency_hz &&
                    std::isfinite(o.source_carrier_frequency_hz) &&
                    o.source_carrier_frequency_hz > 0.0
                ? o.source_carrier_frequency_hz
                : (o.has_glonass_frequency_channel
                       ? signalFrequencyHz(o)
                       : signalFrequencyHz(o.signal, eph));
        cm.loss_of_lock_indicator = o.lli;
        cm.source_loss_of_lock = o.loss_of_lock;
        cm.carrier_observation_type = o.carrier_phase_observation_type;
        if (o.has_carrier_phase) {
            cm.carrier_phase = o.carrier_phase;
        }
        if (o.has_doppler) {
            cm.doppler = o.doppler;
        }
        // Rotate the velocity with the same Sagnac rotation as the position.
        cm.satellite_velocity = {
            st.velocity.x() * cos_a + st.velocity.y() * sin_a,
            -st.velocity.x() * sin_a + st.velocity.y() * cos_a,
            st.velocity.z()};
        cm.satellite_clock_drift = st.clock_drift;
        result.push_back(cm);
        markAccepted(spp_obs);
    }

    finalizePreprocessDiagnostics(diagnostics);
    return {solution, result};
}

} // namespace libgnss
