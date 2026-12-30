#pragma once

#include <optional>
#include <vector>
#include <map>
#include <memory>
#include <string>
#include <cstdint>
#include "types.hpp"

namespace libgnss {

/**
 * @brief Broadcast navigation message provenance used by RINEX 4 records.
 *
 * Existing RINEX 2/3, RTCM, and UBX construction paths leave this at
 * Unknown. The value is metadata only; it does not alter ephemeris
 * selection policy.
 */
enum class NavigationMessageType {
    Unknown,
    LNAV,
    FDMA,
    FNAV,
    INAV,
    D1,
    D2,
    SBAS,
    CNAV,
    CNV1,
    CNV2,
    CNV3,
    L1NV,
    L1OC,
    L3OC,
};

/**
 * @brief RINEX 4 GLONASS CDMA-specific broadcast fields.
 *
 * The common state-vector and clock values remain in Ephemeris.  These
 * optional fields preserve the A16/A17 values that have no legacy FDMA
 * counterpart without changing ephemeris selection policy.
 */
struct GlonassCdmaNavigationData {
    double beta = 0.0;  ///< Broadcast clock acceleration term.
    int data_validity = 0;  ///< 0 valid, 1 invalid, from A16/A17.
    int satellite_type = 0;  ///< Satellite type (M), decimal integer field.
    int source_flags = 0;  ///< RT/RE source flags, decimal 4-bit value (0..15).
    double aode = 0.0;  ///< Age of data ephemeris (EE), days.
    double aodc = 0.0;  ///< Age of data clock (ET), days.
    int attitude_flag = 0;  ///< P2 attitude flag.
    int sign_flag = 0;  ///< Yaw sign flag (sn).
    int urai_orbit = 0;  ///< FE orbit accuracy index.
    int urai_clock = 0;  ///< FT clock accuracy index.
    double tin = 0.0;  ///< Reference time of attitude data, UTC(SU) seconds of day.
    double tau1 = 0.0;  ///< Attitude time constant Tau1 (seconds).
    double tau2 = 0.0;  ///< Attitude time constant Tau2 (seconds).
    double yaw_angle = 0.0;  ///< Initial yaw angle psi_in (radians).
    double angular_rate = 0.0;  ///< Initial angular rate omega_in (rad/s).
    double angular_acceleration = 0.0;  ///< Initial angular acceleration (rad/s2).
    double max_angular_rate = 0.0;  ///< Maximum angular rate (rad/s).
    double pc_x = 0.0;  ///< X phase-center offset in manufacturer coordinates (m).
    double pc_y = 0.0;  ///< Y phase-center offset in manufacturer coordinates (m).
    double pc_z = 0.0;  ///< Z phase-center offset in manufacturer coordinates (m).
    double transmission_time_utc_week = 0.0;  ///< Raw t_tm before UTC→GPST conversion.
    std::optional<double> tgd_l2ocp;  ///< L1OC A16 TGD_L2OCp; blank is preserved.
    std::optional<double> isc_l3ocp;  ///< L3OC A17 ISC_L3OCp; blank is preserved.
};

/**
 * @brief Terms of the modernized Keplerian messages: GPS / QZSS CNAV and
 * CNAV-2, BeiDou B-CNAV1/2/3 (RINEX 4 CNAV, CNV2, CNV1, CNV2, CNV3).
 *
 * The Ephemeris keeps the elements these messages share with LNAV: sqrt_a is
 * sqrt(A0), the semi-major axis at toe, and delta_n is delta-n0.  The orbit
 * adds the semi-major axis rate and the rate of delta-n (IS-GPS-200 Table
 * 30-II, BDS-SIS-ICD-B1C 7.8): computeBroadcastState() applies them whenever
 * Ephemeris::cnav_data is set.  BeiDou TGD_B1Cp / TGD_B2ap are stored in
 * Ephemeris::tgd / tgd_secondary (B-CNAV3: TGD_B2bI in tgd), GPS / QZSS TGD
 * in tgd; health is the record's raw health field.
 */
struct CnavNavigationData {
    double a_dot = 0.0;              ///< Semi-major axis rate (m/s).
    double delta_n0_dot = 0.0;       ///< Rate of the mean motion difference (rad/s^2).
    double t_op = 0.0;               ///< Data predict time of week (s; BDT for BeiDou).
    double transmission_time = 0.0;  ///< t_tm as written (s of week).
    std::optional<int> integrity_flags;  ///< Optional for GPS / QZSS; always set for BeiDou.
    // GPS / QZSS CNAV, CNAV-2
    int urai_ed = 0;
    int urai_ned0 = 0;
    int urai_ned1 = 0;
    int urai_ned2 = 0;
    int wn_op = 0;  ///< Data predict week number, as written.
    std::optional<double> isc_l1ca;
    std::optional<double> isc_l2c;
    std::optional<double> isc_l5i5;
    std::optional<double> isc_l5q5;
    std::optional<double> isc_l1cd;  ///< CNAV-2 only.
    std::optional<double> isc_l1cp;  ///< CNAV-2 only.
    // BeiDou B-CNAV1/2/3
    int satellite_type = 0;  ///< 1 GEO, 2 IGSO, 3 MEO.
    int sisai_oe = 0;
    int sisai_ocb = 0;
    int sisai_oc1 = 0;
    int sisai_oc2 = 0;
    int sismai = 0;
    std::optional<double> isc_b1cd;  ///< B-CNAV1 only.
    std::optional<double> isc_b2ad;  ///< B-CNAV2 only.
};

/// Bits of the Galileo "data sources" word of a RINEX 3.0x / 4.0x navigation
/// record (Ephemeris::data_source_code).
namespace galileo_data_source {
constexpr int kInavE1B = 1 << 0;      ///< I/NAV E1-B
constexpr int kFnavE5aI = 1 << 1;     ///< F/NAV E5a-I
constexpr int kInavE5bI = 1 << 2;     ///< I/NAV E5b-I
constexpr int kClockE5aE1 = 1 << 8;   ///< af0-af2, Toc, SISA for E5a,E1
constexpr int kClockE5bE1 = 1 << 9;   ///< af0-af2, Toc, SISA for E5b,E1
}  // namespace galileo_data_source

/// Galileo SISA index to metres (Galileo OS SIS ICD 2.1, Table 89):
/// 0-49 -> 1 cm steps up to 0.49 m, 50-74 -> 2 cm steps from 0.5 m,
/// 75-99 -> 4 cm steps from 1 m, 100-125 -> 16 cm steps from 2 m.
/// Spare indices (126-254) and 255 (NAPA, no accuracy prediction available)
/// map to -1, the value RINEX navigation files use for NAPA.
inline double galileoSisaMeters(uint8_t sisa_index) {
    if (sisa_index <= 49U) {
        return 0.01 * static_cast<double>(sisa_index);
    }
    if (sisa_index <= 74U) {
        return 0.5 + 0.02 * static_cast<double>(sisa_index - 50U);
    }
    if (sisa_index <= 99U) {
        return 1.0 + 0.04 * static_cast<double>(sisa_index - 75U);
    }
    if (sisa_index <= 125U) {
        return 2.0 + 0.16 * static_cast<double>(sisa_index - 100U);
    }
    return -1.0;
}

/**
 * @brief Satellite ephemeris data
 */
struct Ephemeris {
    Ephemeris() : satellite(), toe(), toc(), tof(), toes(0), sqrt_a(0), e(0), i0(0), omega0(0), omega(0), m0(0),
                  delta_n(0), idot(0), omega_dot(0), cuc(0), cus(0), crc(0), crs(0),
                  cic(0), cis(0), af0(0), af1(0), af2(0), tgd(0), tgd_secondary(0),
                  glonass_taun(0), glonass_gamn(0), glonass_frequency_channel(0),
                  week(0), health(0),
                  ura(0), iodc(0), iode(0), valid(false) {}

    SatelliteId satellite;
    GNSSTime toe;           ///< Time of ephemeris
    GNSSTime toc;           ///< Time of clock
    GNSSTime tof;           ///< Time of frame / transmission
    double toes;            ///< Raw broadcast toe seconds within system week
    
    // Orbital elements
    double sqrt_a;          ///< Square root of semi-major axis
    double e;               ///< Eccentricity
    double i0;              ///< Inclination at reference time
    double omega0;          ///< Right ascension of ascending node
    double omega;           ///< Argument of perigee
    double m0;              ///< Mean anomaly at reference time
    double delta_n;         ///< Mean motion difference
    double idot;            ///< Rate of inclination angle
    double i_dot;           ///< Rate of inclination angle (alias)
    double omega_dot;       ///< Rate of right ascension
    
    // Perturbations
    double cuc, cus;        ///< Cosine/sine terms for argument of latitude
    double crc, crs;        ///< Cosine/sine terms for orbital radius
    double cic, cis;        ///< Cosine/sine terms for inclination
    
    // Clock parameters
    double af0, af1, af2;   ///< Clock bias, drift, drift rate
    double tgd;             ///< Primary group delay / bias parameter
    double tgd_secondary;   ///< Secondary group delay / bias parameter
    double glonass_taun;    ///< GLONASS -tau_n clock bias term
    double glonass_gamn;    ///< GLONASS gamma_n relative frequency bias

    // GLONASS state vector broadcast parameters
    Vector3d glonass_position = Vector3d::Zero();
    Vector3d glonass_velocity = Vector3d::Zero();
    Vector3d glonass_acceleration = Vector3d::Zero();
    int glonass_frequency_channel = 0;
    // A zero FCN is a valid GLONASS channel.  Keep an explicit source
    // presence bit so strict provenance adapters do not confuse an omitted
    // RINEX/RTCM field with a genuine channel zero.
    bool glonass_frequency_channel_present = false;
    // Phase128 parser provenance.  This is metadata only and defaults to
    // valid for programmatically constructed/non-RINEX ephemerides so the
    // legacy path is unchanged.  The RINEX reader sets it false when the
    // canonical fifteen-field GLONASS record cannot be admitted.
    bool glonass_canonical_geph_data_valid = true;
    int glonass_canonical_geph_reject_reason = 0;
    int glonass_age = 0;
    /// GLONASS string-3 health flag ln (1 = malfunction).  Only the UBX-RXM-SFRBX decoder fills it;
    /// RINEX and RTCM records do not carry it and leave 0 (treated as "not present").
    int glonass_ln = 0;
    
    // Status and accuracy
    uint16_t week;          ///< GPS week number
    uint16_t health;        ///< Satellite health word, stored at full width (Galileo E5b HS lives in bits 7-8); 0 = healthy
    double sv_health;       ///< Satellite health (double format)
    double sv_accuracy;     ///< Satellite accuracy
    uint8_t ura;            ///< User range accuracy index
    uint16_t iodc;          ///< Issue of data clock
    uint16_t iode;          ///< Issue of data ephemeris
    int data_source_code = 0;  ///< RINEX nav "data sources" word (Galileo: bit0 I/NAV E1-B, bit1 F/NAV E5a, bit2 I/NAV E5b, bit8 clock E5a/F-NAV, bit9 clock E5b/I-NAV)
    NavigationMessageType navigation_message_type = NavigationMessageType::Unknown;
    std::optional<GlonassCdmaNavigationData> glonass_cdma_data;
    /// Set for GPS / QZSS CNAV, CNAV-2 and BeiDou B-CNAV1/2/3 records, which
    /// NavigationData keeps in cnav_ephemeris_data.
    std::optional<CnavNavigationData> cnav_data;

    bool valid = false;     ///< Ephemeris validity flag
    
    /**
     * @brief Calculate satellite position and velocity
     * @param time Time for calculation
     * @param pos Output satellite position (ECEF)
     * @param vel Output satellite velocity (ECEF)
     * @param clock_bias Output satellite clock bias
     * @param clock_drift Output satellite clock drift
     * @return true if calculation successful
     */
    bool calculateSatelliteState(const GNSSTime& time,
                               Vector3d& pos,
                               Vector3d& vel,
                               double& clock_bias,
                               double& clock_drift,
                               bool use_mrtklib_galileo_mu = true) const;
    
    /**
     * @brief Check if ephemeris is valid for given time
     */
    bool isValid(const GNSSTime& time) const;
    
    /**
     * @brief Get age of ephemeris data
     */
    double getAge(const GNSSTime& time) const;
};

/**
 * @brief Whether a broadcast ephemeris is marked healthy (RTKLIB satexclude()).
 *
 * Healthy means the full-width health word is zero. For QZSS, bit 0 (the L6
 * LEX health bit) is masked because it does not affect L1/L2/L5 positioning;
 * any other set bit, or any non-zero health on the other systems, is unhealthy.
 * No GLONASS special case and no URA/variance rule.
 *
 * @param system System whose rule applies (QZSS masks bit 0).
 */
inline bool ephemerisHealthy(const Ephemeris& eph, GNSSSystem system) {
    uint32_t health = eph.health;
    if (system == GNSSSystem::QZSS) {
        health &= ~static_cast<uint32_t>(1);
    }
    return health == 0;
}

/// Same as above, taking the system from the ephemeris' own satellite id.
inline bool ephemerisHealthy(const Ephemeris& eph) {
    return ephemerisHealthy(eph, eph.satellite.system);
}

/**
 * @brief Ionospheric model parameters
 */
struct IonosphereModel {
    // Klobuchar model parameters
    double alpha[4] = {0};  ///< Alpha coefficients
    double beta[4] = {0};   ///< Beta coefficients
    
    // NeQuick model parameters (Galileo)
    double ai[3] = {0};     ///< Effective ionization level coefficients
    
    bool valid = false;
    
    /**
     * @brief Calculate ionospheric delay
     * @param time GPS time
     * @param user_pos User position (geodetic)
     * @param sat_pos Satellite position (ECEF)
     * @param frequency Signal frequency in Hz
     * @return Ionospheric delay in meters
     */
    double calculateDelay(const GNSSTime& time,
                        const GeodeticCoord& user_pos,
                        const Vector3d& sat_pos,
                        double frequency) const;
};

/**
 * @brief Tropospheric model parameters
 */
struct TroposphereModel {
    enum class ModelType {
        SAASTAMOINEN,
        HOPFIELD,
        NEILL,
        GMF
    };
    
    ModelType type = ModelType::SAASTAMOINEN;
    
    /**
     * @brief Calculate tropospheric delay
     * @param user_pos User position (geodetic)
     * @param elevation Satellite elevation angle in radians
     * @param time Time (for seasonal variations)
     * @return Tropospheric delay in meters
     */
    double calculateDelay(const GeodeticCoord& user_pos,
                        double elevation,
                        const GNSSTime& time = GNSSTime()) const;
};

/**
 * @brief Navigation data collection
 */
class NavigationData {
public:
    std::map<SatelliteId, std::vector<Ephemeris>> ephemeris_data;
    /**
     * GPS / QZSS CNAV, CNAV-2 and BeiDou B-CNAV1/2/3 records (RINEX 4), kept
     * apart from ephemeris_data: getEphemeris(), every solver and the RINEX /
     * RTCM writers keep using the LNAV / D1 / D2 records, and a caller that
     * wants a modernized message asks for it with getCnavEphemeris().
     */
    std::map<SatelliteId, std::vector<Ephemeris>> cnav_ephemeris_data;
    IonosphereModel ionosphere_model;
    TroposphereModel troposphere_model;

    NavigationData();

    /**
     * @brief Monotonic revision for supported navigation-data mutations.
     *
     * Consumers that retain a navigation-dependent result for a bounded
     * operation (for example, one synchronous RTK epoch) can use this value
     * together with object identity to fail closed when the navigation
     * container has been replaced or updated.  Direct writes to the public
     * containers are not revisioned; such callers should use addEphemeris(),
     * clear(), or otherwise avoid retaining dependent results.
     */
    std::uint64_t getRevision() const { return revision_; }

    /**
     * @brief Which Galileo broadcast ephemerides getEphemeris() may select.
     *
     * Galileo broadcasts I/NAV (clock referenced to E1/E5b) and F/NAV (E1/E5a)
     * records with the same IODnav. SSR services that reference the I/NAV
     * clock (Galileo HAS) must never be paired with an F/NAV record.
     * Any (default) keeps the historical selection; INavOnly skips records
     * whose data-source word lacks the I/NAV clock bit (bit 9).
     */
    enum class GalileoEphemerisSource { Any, INavOnly };
    void setGalileoEphemerisSource(GalileoEphemerisSource source);
    GalileoEphemerisSource galileoEphemerisSource() const { return galileo_ephemeris_source_; }

    /**
     * @brief Causal (real-time equivalent) ephemeris selection.
     *
     * When set, getEphemeris() and getCnavEphemeris() only consider records
     * already broadcast at the query time (ephemerisAvailableFrom()): a
     * receiver cannot use the next upload before it is on air. Off (default):
     * the record whose toe is nearest wins, whenever it was broadcast.
     */
    void setCausal(bool causal);
    bool causal() const { return causal_; }

    /**
     * @brief Which BeiDou broadcast ephemerides getEphemeris() may select.
     *
     * D1D2 (default) uses the D1 / D2 records of ephemeris_data, with the
     * SSR IODE read as a toe index (RTKLIB / MADOCALIB). BCnav1 uses the
     * B-CNAV1 (RINEX 4 CNV1) records of cnav_ephemeris_data and matches the
     * SSR IODE against their IODE: BDS PPP-B2b corrections refer to them.
     */
    enum class BeiDouEphemerisSource { D1D2, BCnav1 };
    void setBeiDouEphemerisSource(BeiDouEphemerisSource source);
    BeiDouEphemerisSource beiDouEphemerisSource() const { return beidou_ephemeris_source_; }

    /**
     * @brief Add ephemeris data
     *
     * Each satellite's records are kept sorted by toe, with ties broken by a
     * fixed total order (Galileo I/NAV before F/NAV, then data_source_code,
     * iode, iodc, toc, af0..af2, ...), so the stored order, and therefore the
     * record getEphemeris() picks among equal-toe copies, does not depend on
     * the order records were added in.
     */
    void addEphemeris(const Ephemeris& eph);

    /**
     * @brief Add an ephemeris unless an identical broadcast record is present.
     *
     * Two records are the same broadcast when satellite, IODE, toe, toc and
     * (for Galileo) the I/NAV vs F/NAV clock source match. Returns true when added.
     * Useful when merging ephemerides decoded from a stream that repeats them.
     */
    bool addEphemerisIfNew(const Ephemeris& eph);
    /** The held record that is the same broadcast as `eph` (see addEphemerisIfNew()), or null. */
    const Ephemeris* findSameBroadcast(const Ephemeris& eph) const;

    /**
     * @brief Remove exactly one stored record, identified by every field.
     *
     * Erases the first record of `eph.satellite` that equals `eph` in every
     * field (the same total order addEphemeris() sorts by, plus the satellite
     * and GLONASS ln); a record that merely shares satellite, issue or toe is
     * left alone.  Returns true when a record was erased.  Used by
     * `gnss live --ubx-nav` to take back a record it merged and later found
     * to conflict with a second copy of the same issue; nothing else calls it.
     */
    bool removeEphemeris(const Ephemeris& eph);

    /**
     * @brief Age past toe [s] at which a broadcast record serves no epoch any more.
     *
     * Ephemeris::isValid() accepts at most 4 h; the rest is margin.
     */
    static constexpr double kStaleEphemerisAge = 6.0 * 3600.0;

    /**
     * @brief Drop the ephemerides (CNAV ones too) whose toe is before `time`.
     *
     * For receivers that run for days: a stream brings a new record per
     * satellite every 10 min to 2 h, and all of them were kept. Records without
     * a resolved week stay. Returns the number dropped.
     */
    size_t discardEphemeridesBefore(const GNSSTime& time);

    /**
     * @brief Add a CNAV / CNAV-2 / B-CNAV record to cnav_ephemeris_data.
     *
     * Each satellite's records are sorted by the same total order as
     * addEphemeris(); a record identical in every field to a stored one is
     * not added twice.
     */
    void addCnavEphemeris(const Ephemeris& eph);

    /**
     * @brief Best modernized-message record of `type` for `sat` at `time`.
     *
     * Among records of that message type that are valid at `time` (the same
     * window as getEphemeris()), the one whose toe is closest.  With
     * desired_iode >= 0 only records with that IODE qualify (BeiDou B-CNAV1/2
     * carry one; CNAV and B-CNAV3 records have IODE 0).  Null when none.
     */
    const Ephemeris* getCnavEphemeris(const SatelliteId& sat,
                                      const GNSSTime& time,
                                      NavigationMessageType type,
                                      int desired_iode = -1) const;
    
    /**
     * @brief Get best ephemeris for satellite at given time
     */
    const Ephemeris* getEphemeris(const SatelliteId& sat, const GNSSTime& time) const;

    /**
     * @brief Get best ephemeris matching a desired IODE.
     *
     * When desired_iode >= 0, require the ephemeris referenced by an SSR orbit
     * correction, as RTKLIB's ephpos(...,ssr->iode,...) does. BeiDou SSR IODE
     * is matched against the broadcast toe modulo 2048 seconds. Returns null
     * when no matching valid ephemeris exists. When desired_iode < 0, uses the
     * ordinary nearest-age selection.
     */
    const Ephemeris* getEphemeris(const SatelliteId& sat, const GNSSTime& time,
                                  int desired_iode) const;

    /**
     * @brief True when MADOCALIB seleph() would admit a Galileo broadcast
     * ephemeris for MADOCA SSR at this epoch.
     */
    bool hasMadocaGalileoEphemeris(const SatelliteId& sat,
                                   const GNSSTime& time,
                                   int desired_iode) const;

    /**
     * @brief Get all ephemeris for satellite
     */
    std::vector<Ephemeris> getEphemeris(const SatelliteId& sat) const;

    /**
     * @brief Calculate satellite position and clock
     */
    bool calculateSatelliteState(const SatelliteId& sat,
                               const GNSSTime& time,
                               Vector3d& position,
                               Vector3d& velocity,
                               double& clock_bias,
                               double& clock_drift) const;

    /**
     * @brief Calculate satellite state using the strictly IODE-matched ephemeris.
     */
    bool calculateSatelliteState(const SatelliteId& sat,
                               const GNSSTime& time,
                               Vector3d& position,
                               Vector3d& velocity,
                               double& clock_bias,
                               double& clock_drift,
                               int desired_iode) const;
    
    /**
     * @brief Calculate elevation and azimuth angles
     */
    struct SatelliteGeometry {
        double elevation;   ///< Elevation angle in radians
        double azimuth;     ///< Azimuth angle in radians
        double distance;    ///< Geometric distance in meters
    };
    
    SatelliteGeometry calculateGeometry(const Vector3d& receiver_pos,
                                      const Vector3d& satellite_pos) const;
    
    /**
     * @brief Check if navigation data is available for satellite
     */
    bool hasEphemeris(const SatelliteId& sat, const GNSSTime& time) const;
    
    /**
     * @brief Clear all navigation data
     */
    void clear();
    
    /**
     * @brief Check if navigation data is empty
     *
     * Looks at ephemeris_data only: records in cnav_ephemeris_data alone do
     * not make the data usable by getEphemeris() and the solvers.
     */
    bool isEmpty() const;
    
    /**
     * @brief Get statistics
     */
    struct NavigationStats {
        size_t total_ephemeris = 0;
        size_t valid_ephemeris = 0;
        size_t num_satellites = 0;
        std::map<GNSSSystem, size_t> satellites_per_system;
        GNSSTime oldest_ephemeris;
        GNSSTime newest_ephemeris;
    };
    
    NavigationStats getStats(const GNSSTime& current_time) const;

    /**
     * @brief Bound the satellite-state memo (0 = unbounded, the default).
     *
     * Entries are keyed by (satellite, time) and only cleared when an ephemeris is added, so a
     * long-running consumer that never receives a new ephemeris (for example gnss_live with a
     * navigation RINEX) would otherwise grow the memo with every epoch. With a limit the memo is
     * dropped when it reaches that many entries; results are unaffected, only recomputed.
     */
    void setSatelliteStateCacheLimit(size_t max_entries) { satellite_state_cache_limit_ = max_entries; }

    /**
     * @brief Limit for programs that go through the epochs once, in order.
     *
     * An epoch adds about 100 entries of 150 bytes and never reads those of
     * earlier epochs, so this many (0.3 MB) hold any single epoch.
     */
    static constexpr size_t kSequentialStateCacheLimit = 2048;
    size_t satelliteStateCacheSize() const { return satellite_state_cache_.size(); }

private:
    struct SatelliteStateCacheKey {
        SatelliteId satellite;
        GNSSTime time;
        int desired_iode = -1;

        bool operator<(const SatelliteStateCacheKey& other) const {
            if (satellite < other.satellite) {
                return true;
            }
            if (other.satellite < satellite) {
                return false;
            }
            if (time < other.time) {
                return true;
            }
            if (other.time < time) {
                return false;
            }
            return desired_iode < other.desired_iode;
        }
    };

    struct SatelliteStateCacheValue {
        Vector3d position = Vector3d::Zero();
        Vector3d velocity = Vector3d::Zero();
        double clock_bias = 0.0;
        double clock_drift = 0.0;
        bool valid = false;
    };

    mutable std::map<SatelliteStateCacheKey, SatelliteStateCacheValue>
        satellite_state_cache_;
    std::uint64_t revision_ = 0;
    size_t satellite_state_cache_limit_ = 0;
    GalileoEphemerisSource galileo_ephemeris_source_ = GalileoEphemerisSource::Any;
    BeiDouEphemerisSource beidou_ephemeris_source_ = BeiDouEphemerisSource::D1D2;
    bool causal_ = false;
};

/**
 * @brief When a broadcast record is first available to a receiver.
 *
 * Its transmission time when known (receiver RINEX NAV, RTCM / UBX
 * decoders). Merged BRDC files write it as unknown (0.9999E9); then the
 * offset at which each system starts broadcasting a record, as seen on the
 * receiver RINEX NAV of the cssrlib-data Kamakura hours: GPS two hours
 * before toe, QZSS one hour before, Galileo (after toe there) and the other
 * systems from toe.
 */
GNSSTime ephemerisAvailableFrom(const Ephemeris& eph);

/**
 * @brief Date stream-decoded ephemerides without a transmission time.
 *
 * RTCM 1019 / 1042 / 1044 / 1045 / 1046 carry no transmission time. Each
 * record of `decoded` whose tof is unset takes the tof of the same broadcast
 * already in `held` (a rebroadcast keeps its first reception), else
 * `reception_time` when given: the stream time it arrived at, i.e. the
 * latest observation epoch decoded before it. The records are then added to
 * `held` (addEphemerisIfNew()).
 */
void stampEphemerisReceptionTimes(NavigationData& decoded, NavigationData& held,
                                  const GNSSTime* reception_time);

/**
 * @brief Precise orbit and clock data
 */
struct PreciseOrbitClock {
    SatelliteId satellite;
    GNSSTime time;
    
    Vector3d position;      ///< Precise position (ECEF)
    Vector3d velocity;      ///< Precise velocity (ECEF)
    double clock_bias;      ///< Precise clock bias
    double clock_drift;     ///< Precise clock drift
    
    // Accuracy indicators
    double position_sigma;  ///< Position accuracy (1-sigma)
    double clock_sigma;     ///< Clock accuracy (1-sigma)
    
    bool position_valid = false;
    bool clock_valid = false;
};

/**
 * @brief Periodic relativistic satellite clock correction for precise clocks
 *
 * IGS SP3 and RINEX clock products exclude the periodic relativistic effect
 * of the satellite clock (IGS conventions; IERS Conventions 2010 eq. 10.17),
 * which users add as dt_rel = -2 (r . v) / c^2 with the satellite position
 * and velocity in ECEF at transmission time (RTKLIB peph2pos() does the
 * same). Broadcast clocks carry the equivalent term through the
 * eccentric-anomaly expression of the navigation message instead.
 *
 * @return correction in seconds, to be added to the product clock bias
 */
inline double preciseClockRelativisticCorrection(const Vector3d& position,
                                                 const Vector3d& velocity) {
    return -2.0 * position.dot(velocity) /
        (constants::SPEED_OF_LIGHT * constants::SPEED_OF_LIGHT);
}

/**
 * @brief Precise products manager
 */
class PreciseProducts {
public:
    std::map<SatelliteId, std::vector<PreciseOrbitClock>> orbit_clock_data;

    /// SP3 positions refer to the antenna phase centre instead of the
    /// centre of mass (set by loadSP3File() for an SP3 whose "/*" comment
    /// says "ANTENNA PHASE CENTER", as `gnss nav-products` writes); PPP then
    /// skips the satellite PCO.
    bool orbits_at_antenna_phase_center = false;

    /**
     * @brief Add precise orbit/clock data
     */
    void addOrbitClock(const PreciseOrbitClock& data);
    
    /**
     * @brief Interpolate precise orbit and clock
     *
     * Returns true when the orbit can be interpolated. The clock is the
     * product clock as published (SP3 / RINEX clock), i.e. without the
     * periodic relativistic term; see preciseClockRelativisticCorrection().
     * When no clock sample is usable for the query, clock_bias and
     * clock_drift are zero and *clock_available (if given) is false.
     */
    bool interpolateOrbitClock(const SatelliteId& sat,
                             const GNSSTime& time,
                             Vector3d& position,
                             Vector3d& velocity,
                             double& clock_bias,
                             double& clock_drift,
                             bool* clock_available = nullptr) const;
    
    /**
     * @brief Load SP3 orbit file
     */
    bool loadSP3File(const std::string& filename);
    
    /**
     * @brief Load precise clock file
     */
    bool loadClockFile(const std::string& filename);
    
    /**
     * @brief Check data availability
     */
    bool hasData(const SatelliteId& sat, const GNSSTime& time) const;
    
    /**
     * @brief Clear all data
     */
    void clear();
};

/**
 * @brief SSR orbit/clock correction sample
 */
struct SSROrbitClockCorrection {
    SatelliteId satellite;
    GNSSTime time;
    GNSSTime orbit_reference_time;
    GNSSTime clock_reference_time;

    Vector3d orbit_correction_ecef = Vector3d::Zero();   ///< Orbit delta in meters (ECEF or RAC per container flag)
    double clock_correction_m = 0.0;                     ///< Clock delta in meters
    double base_clock_correction_m = 0.0;                  ///< Base (ST3) clock delta stashed for SIS sampling
    GNSSTime base_clock_reference_time;                    ///< Reference time for base_clock_correction_m
    double mrtklib_base_clock_correction_m = 0.0;           ///< First same-epoch base clock retained for literal parity
    GNSSTime mrtklib_base_clock_reference_time;
    double ura_sigma_m = 0.0;                            ///< SSR URA sigma in meters
    std::map<uint8_t, double> code_bias_m;               ///< SSR code biases keyed by RTCM signal id
    std::map<uint8_t, double> phase_bias_m;              ///< SSR phase biases keyed by RTCM signal id
    std::map<uint8_t, double> code_bias_rtklib_m;        ///< CLAS biases keyed by exact RTKLIB CODE_*
    std::map<uint8_t, double> phase_bias_rtklib_m;       ///< CLAS biases keyed by exact RTKLIB CODE_*
    std::map<uint8_t, int> phase_bias_discnt;            ///< SSR phase-bias discontinuity counters keyed by RTCM signal id
    int bias_network_id = 0;                             ///< Optional CLAS bias network id (0 when unset)
    int atmos_network_id = 0;                            ///< Optional CLAS atmosphere network id (0 when unset)
    int clock_network_id = 0;                            ///< Clock provenance on ingest (0=base ST3, >0=ST11 network)
    int iode = -1;                                       ///< IODE the orbit correction references (-1 when unset)
    int ssr_orbit_iod = -1;
    int ssr_clock_iod = -1;
    std::map<std::string, std::string> atmos_tokens;     ///< Optional atmospheric metadata tokens

    bool orbit_valid = false;
    bool clock_valid = false;
    bool clock_withdrawn = false;                       ///< Explicit invalid clock cell in the current CLAS network bank
    /// End of a held update (PPPProcessor held-sample loaders): from this
    /// time until the satellite's next sample there is no correction, and no
    /// earlier sample is reused.
    bool hold_end = false;
    bool base_clock_valid = false;
    bool mrtklib_base_clock_valid = false;
    bool ura_valid = false;
    bool code_bias_valid = false;
    bool phase_bias_valid = false;
    bool atmos_valid = false;
};

enum class SSRClockSelectionPolicy {
    MergedInterpolate,
    ClaslibBaseHold,
    MrtklibLiteralBaseHold,
};

struct SSRCorrectionStatus {
    bool orbit_valid = false;
    bool orbit_withdrawn = false;
    bool clock_valid = false;
    bool clock_withdrawn = false;
    bool ura_valid = false;
    bool code_bias_valid = false;
    bool phase_bias_valid = false;
    bool atmos_valid = false;
    GNSSTime orbit_reference_time;
    GNSSTime clock_reference_time;
    GNSSTime ura_reference_time;
    GNSSTime code_bias_reference_time;
    GNSSTime phase_bias_reference_time;
    GNSSTime atmos_reference_time;
    int orbit_iode = -1;
    int ssr_orbit_iod = -1;
    int ssr_clock_iod = -1;
};

/**
 * @brief Minimal SSR correction manager
 *
 * This stores orbit/clock corrections keyed by satellite and epoch and can
 * linearly interpolate them. The current loader accepts a simple CSV format:
 * `week,tow,sat,dx,dy,dz,dclock_m[,ura_sigma_m=<m>][,cbias:<id>=<m>...][,pbias:<id>=<m>...][,bias_network_id=<n>][,atmos_<name>=<value>...]`
 */
class SSRProducts {
public:
    std::map<SatelliteId, std::vector<SSROrbitClockCorrection>> orbit_clock_corrections;
    std::vector<SSROrbitClockCorrection> clas_trop_bank_corrections;

    /**
     * Causal (real-time equivalent) lookups: interpolateCorrection() never
     * uses a sample tagged after the requested time, whatever its
     * allow_future_samples argument, and returns false before the first
     * sample of a satellite. The flag is a lookup mode, so clear() keeps it.
     */
    void setCausal(bool causal) { causal_ = causal; }
    bool causal() const { return causal_; }

    void addCorrection(const SSROrbitClockCorrection& correction);
    void addCorrections(const std::vector<SSROrbitClockCorrection>& corrections);

    bool interpolateCorrection(const SatelliteId& sat,
                               const GNSSTime& time,
                               Vector3d& orbit_correction_ecef,
                               double& clock_correction_m,
                               double* ura_sigma_m = nullptr,
                               std::map<uint8_t, double>* code_bias_m = nullptr,
                               std::map<uint8_t, double>* phase_bias_m = nullptr,
                               std::map<std::string, std::string>* atmos_tokens = nullptr,
                               GNSSTime* atmos_reference_time = nullptr,
                               GNSSTime* phase_bias_reference_time = nullptr,
                               GNSSTime* clock_reference_time = nullptr,
                               int preferred_network_id = 0,
                               int* orbit_iode = nullptr,
                               std::map<uint8_t, int>* phase_bias_discnt = nullptr,
                               SSRCorrectionStatus* status = nullptr,
                               bool allow_future_samples = true,
                               double* base_clock_correction_m = nullptr,
                               bool* base_clock_valid = nullptr,
                               SSRClockSelectionPolicy clock_selection_policy =
                                   SSRClockSelectionPolicy::MergedInterpolate,
                               std::map<uint8_t, double>* code_bias_rtklib_m = nullptr,
                               std::map<uint8_t, double>* phase_bias_rtklib_m = nullptr) const;

    bool heldQzssPhaseBiasForServiceNetwork(
        const SatelliteId& sat,
        const GNSSTime& time,
        int service_network_id,
        std::map<uint8_t, double>* phase_bias_m,
        std::map<uint8_t, int>* phase_bias_discnt = nullptr,
        GNSSTime* phase_bias_reference_time = nullptr,
        bool include_equal_time_group = false,
        double max_hold_age_seconds = -1.0) const;

    bool heldClasPhaseBiasForServiceNetwork(
        const SatelliteId& sat,
        const GNSSTime& time,
        int service_network_id,
        std::map<uint8_t, double>* phase_bias_m,
        std::map<uint8_t, int>* phase_bias_discnt = nullptr,
        GNSSTime* phase_bias_reference_time = nullptr,
        bool apply_reception_lag = true,
        double max_hold_age_seconds = -1.0) const;

    bool heldAtmosTokensForNetwork(int network_id,
                                   const GNSSTime& time,
                                   double max_age_seconds,
                                   std::map<std::string, std::string>& atmos_tokens,
                                   GNSSTime* atmos_reference_time = nullptr) const;

    bool heldClasTropTokens(const GNSSTime& time,
                            double max_age_seconds,
                            int network_id,
                            int minimum_grid_count,
                            std::map<std::string, std::string>& atmos_tokens,
                            GNSSTime* atmos_reference_time = nullptr) const;

    const std::map<std::string, std::string>* heldClasAtmosBankTokens(
        const GNSSTime& time,
        double max_age_seconds,
        int network_id,
        GNSSTime* atmos_reference_time = nullptr) const;

    /**
     * @brief Integer atmosphere keys of one correction row, parsed once.
     *
     * Each field reproduces a std::stoi() of the named atmos token (the
     * *_valid flag is false when the token is absent or stoi() throws).
     */
    struct ClasAtmosRowKeys {
        bool has_trop = false;  ///< atmos_valid row with an atmos_trop_* token
        bool trop_network_valid = false;
        int trop_network_id = 0;       ///< atmos_trop_network_id, else atmos_network_id
        int trop_residual_count = -1;  ///< ';'-separated atmos_trop_residuals_m count, -1 if absent
        bool atmos_network_valid = false;
        int atmos_network_id = 0;  ///< atmos_network_id
        int atmos_grid_count = 0;  ///< atmos_grid_count, 0 when absent or invalid
    };

    /**
     * @brief Parsed atmosphere keys aligned with orbit_clock_corrections[sat].
     *
     * Returns nullptr when the satellite has no corrections. The index is built
     * lazily and rebuilt after any mutation through this class.
     */
    const std::vector<ClasAtmosRowKeys>* clasAtmosRowKeys(const SatelliteId& sat) const;

    bool loadCSVFile(const std::string& filename);

    bool hasData(const SatelliteId& sat, const GNSSTime& time) const;

    bool orbitCorrectionsAreRac() const { return orbit_corrections_are_rac_; }
    void setOrbitCorrectionsAreRac(bool enabled) { orbit_corrections_are_rac_ = enabled; }

    void clear();

private:
    struct HeldTokenCacheEntry {
        GNSSTime time;
        double max_age_seconds = 0.0;
        int network_id = 0;
        int minimum_grid_count = 0;
        bool found = false;
        std::map<std::string, std::string> tokens;
        GNSSTime reference_time;
    };

    bool heldAtmosTokensForNetworkUncached(int network_id,
                                           const GNSSTime& time,
                                           double max_age_seconds,
                                           std::map<std::string, std::string>& atmos_tokens,
                                           GNSSTime* atmos_reference_time) const;
    bool heldClasTropTokensUncached(const GNSSTime& time,
                                    double max_age_seconds,
                                    int network_id,
                                    int minimum_grid_count,
                                    std::map<std::string, std::string>& atmos_tokens,
                                    GNSSTime* atmos_reference_time) const;
    struct ClasAtmosRowIndex {
        std::size_t row_count = 0;
        std::vector<ClasAtmosRowKeys> keys;
        std::vector<std::size_t> trop_rows;  ///< rows with has_trop, ascending
    };

    void invalidateHeldTokenCaches() const;
    const std::map<SatelliteId, ClasAtmosRowIndex>& clasAtmosRowIndex() const;

    bool causal_ = false;
    bool orbit_corrections_are_rac_ = false;
    // Memoized held-token lookups for the current epoch. The lookups are pure
    // functions of their arguments and the stored corrections, but CLAS OSR
    // repeats them per satellite and per filter pass; every mutation of the
    // correction containers clears these caches.
    mutable std::vector<HeldTokenCacheEntry> held_atmos_token_cache_;
    mutable std::vector<HeldTokenCacheEntry> held_trop_token_cache_;
    // Parsed atmosphere keys for every orbit_clock_corrections row, so CLAS
    // OSR does not re-run string-keyed token lookups on every row of its
    // 120 s atmosphere window and 3600 s held-troposphere window at every
    // receiver epoch. Built lazily and cleared with the held-token caches.
    mutable std::map<SatelliteId, ClasAtmosRowIndex> clas_atmos_row_index_;
    mutable bool clas_atmos_row_index_valid_ = false;
};

/**
 * @brief IONEX latitude row stored as a longitude grid.
 */
struct IONEXLatitudeRow {
    double latitude_deg = 0.0;
    double longitude_start_deg = 0.0;
    double longitude_end_deg = 0.0;
    double longitude_step_deg = 0.0;
    double height_km = 0.0;
    std::vector<double> values_tecu;
};

/**
 * @brief Single IONEX TEC/RMS map at an epoch.
 */
struct IONEXMap {
    GNSSTime time;
    std::vector<IONEXLatitudeRow> rows;
};

/**
 * @brief Minimal IONEX product manager.
 *
 * This loader stores TEC and RMS maps and can interpolate a vertical TEC value
 * at a latitude/longitude/time sample. The current implementation is intended
 * as a core product container and future PPP hook point.
 */
class IONEXProducts {
public:
    std::string version;
    std::string system;
    int interval_s = 0;
    int map_dimension = 0;
    int exponent = 0;
    double base_radius_km = 0.0;
    double elevation_cutoff_deg = 0.0;
    std::string mapping_function;
    std::vector<double> latitude_grid;
    std::vector<double> longitude_grid;
    std::vector<double> height_grid;
    int auxiliary_dcb_entries = 0;
    std::vector<IONEXMap> tec_maps;
    std::vector<IONEXMap> rms_maps;

    bool loadIONEXFile(const std::string& filename);

    bool interpolateTecu(const GNSSTime& time,
                         double latitude_deg,
                         double longitude_deg,
                         double& tecu,
                         double* rms_tecu = nullptr) const;

    bool hasData(const GNSSTime& time) const;

    void clear();
};

/**
 * @brief Minimal differential code bias product entry.
 */
struct DCBEntry {
    std::string bias_type;
    SatelliteId satellite;
    std::string observation_1;
    std::string observation_2;
    std::string unit;
    double bias = 0.0;
    double sigma = 0.0;
    bool valid = false;
    /// Validity interval of the row; a zero week means open on that side.
    GNSSTime valid_from;
    GNSSTime valid_until;
};

/**
 * @brief Minimal Bias-SINEX / IONEX auxiliary DCB product manager.
 */
class DCBProducts {
public:
    std::vector<DCBEntry> entries;

    bool loadFile(const std::string& filename);

    bool getBias(const SatelliteId& sat,
                 const std::string& bias_type,
                 const std::string& observation_1,
                 const std::string& observation_2,
                 double& bias,
                 double* sigma = nullptr) const;

    /// The observable-specific (OSB) row of a satellite's code or phase
    /// observable (e.g. "C1C") for `time`: the row whose validity interval
    /// holds `time`, or else the row nearest to it in time (a product of the
    /// day before still applies). nullptr when the satellite has none.
    const DCBEntry* findObservableBias(const SatelliteId& sat,
                                       const std::string& observation,
                                       const GNSSTime& time) const;

    void clear();
};

} // namespace libgnss
