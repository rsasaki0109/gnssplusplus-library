#pragma once

#include <string>
#include <vector>
#include <cstddef>
#include <fstream>
#include <memory>
#include "../core/observation.hpp"
#include "../core/navigation.hpp"
#include "../core/glonass_provenance.hpp"
#include "rinex4.hpp"

namespace libgnss {
namespace io {

/**
 * @brief RINEX file reader/writer
 * 
 * Supports RINEX 2.x/3.x and the scoped RINEX 4 observation/navigation reader
 */
class RINEXReader {
public:
    /**
     * @brief RINEX file type
     */
    enum class FileType {
        OBSERVATION,
        NAVIGATION,
        METEOROLOGICAL,
        CLOCK,
        UNKNOWN
    };
    
    /**
     * @brief RINEX version information
     */
    struct RINEXHeader {
        double version = 0.0;
        FileType file_type = FileType::UNKNOWN;
        std::string satellite_system;
        std::string program;
        std::string run_by;
        std::string date;
        std::string marker_name;
        std::string marker_number;
        std::string observer;
        std::string agency;
        std::string receiver_number;
        std::string receiver_type;
        std::string receiver_version;
        std::string antenna_number;
        std::string antenna_type;
        // Keep explicit presence bits: an omitted optional header line must
        // not be confused with a valid zero vector by source-complete raw
        // reference admission.
        Vector3d approximate_position = Vector3d::Zero();
        Vector3d antenna_delta = Vector3d::Zero();
        bool has_approximate_position = false;
        bool has_antenna_delta = false;
        std::vector<std::string> observation_types;
        // RINEX 3/4: per-system observation types (key = system char, e.g. "G", "R", "E")
        std::map<char, std::vector<std::string>> system_obs_types;
        std::map<SatelliteId, int> glonass_frequency_channels;
        // Keep the uncollapsed header ledger for strict opt-in GLONASS FCN
        // provenance.  The map above remains the legacy/default API.
        std::vector<GlonassFrequencyChannelEntry>
            glonass_frequency_channel_entries;
        std::size_t glonass_frequency_channel_malformed_entries = 0U;
        // Preserve the fixed-label state independently of the legacy map.
        // Absent and valid-empty labels are both eligible for broadcast-geph
        // fallback under Phase128; malformed labels remain fail-closed.
        GlonassFrequencyChannelHeaderStatus
            glonass_frequency_channel_header_status =
                GlonassFrequencyChannelHeaderStatus::Absent;
        std::size_t glonass_frequency_channel_header_label_lines = 0U;
        double interval = 0.0;
        GNSSTime first_obs;
        GNSSTime last_obs;
        int leap_seconds = 0;
        int num_satellites = 0;
        std::map<std::string, std::string> comments;
    };
    
    RINEXReader();
    ~RINEXReader() = default;

    /**
     * @brief Prefer QZSS L1L/L1X observations over L1C when available.
     */
    void setQzssL1Preference(bool prefer_l1l) { qzss_prefer_l1l_ = prefer_l1l; }

    /**
     * @brief Check whether QZSS L1L/L1X preference is enabled.
     */
    bool qzssL1Preference() const { return qzss_prefer_l1l_; }

    /**
     * @brief Prefer QZSS L5Q/L5X observations over L2L for the secondary PPP signal.
     */
    void setQzssSecondaryL5Preference(bool prefer_l5) {
        qzss_prefer_l5_secondary_ = prefer_l5;
    }

    /**
     * @brief Check whether QZSS secondary L5 preference is enabled.
     */
    bool qzssSecondaryL5Preference() const { return qzss_prefer_l5_secondary_; }

    /**
     * @brief Preserve one selected observation for every supported frequency band.
     *
     * The default reader contract emits only the primary and secondary signals.
     * Per-frequency PPP-AR callers can enable this mode so L3/L4 observations
     * needed by extra-wide-lane ambiguity resolution are not discarded at ingest.
     */
    void setPreserveAdditionalFrequencyBands(bool preserve) {
        preserve_additional_frequency_bands_ = preserve;
    }

    bool preservesAdditionalFrequencyBands() const {
        return preserve_additional_frequency_bands_;
    }

    // RINEX 3 only: filter to fixed MALIB default header-selected codes.
    // Does not expand the native supported-band emission policy.
    void setSourceHeaderTrackingFilter(bool enabled) {
        source_header_tracking_filter_ = enabled;
    }
    
    /**
     * @brief Open RINEX file
     */
    bool open(const std::string& filename);
    
    /**
     * @brief Close file
     */
    void close();
    
    /**
     * @brief Read header
     */
    bool readHeader(RINEXHeader& header);
    
    /**
     * @brief Read observation data
     */
    bool readObservationEpoch(ObservationData& obs_data);

    /**
     * @brief Position of the next record, to read from there again with
     * seekTo() (gnss solve --combined reads its epochs again backward).
     * -1 when the file is not open or no longer readable.
     */
    std::streampos tell();

    /**
     * @brief Continue reading at a position returned by tell().
     */
    bool seekTo(std::streampos position);
    
    /**
     * @brief Read all observation data
     */
    bool readAllObservations(ObservationSeries& obs_series);
    
    /**
     * @brief Read navigation data
     */
    bool readNavigationData(NavigationData& nav_data);
    
    /**
     * @brief Get file type
     */
    FileType getFileType() const { return header_.file_type; }
    
    /**
     * @brief Get RINEX version
     */
    double getVersion() const { return header_.version; }

    /**
     * @brief Check whether the current file uses the RINEX 4 data-record
     * syntax.
     *
     * RINEX 4 observation records are not interchangeable with the fixed
     * column RINEX 3 epoch parser, and RINEX 4 navigation records have an
     * explicit data-record header.  Keep this boundary visible to callers
     * instead of treating every version at or above 3 as RINEX 3.
     */
    bool isRinex4() const { return header_.version >= 4.0 && header_.version < 5.0; }
    
    /**
     * @brief Check if file is open
     */
    bool isOpen() const { return file_.is_open(); }

    /// Observation epochs skipped because their epoch line or satellite rows
    /// could not be read (each reported once on stderr with its line).
    std::size_t malformedEpochCount() const { return malformed_epochs_; }
    /// Observation values that were not a number (read as missing).
    std::size_t malformedValueCount() const { return malformed_values_; }
    
    /**
     * @brief Get current line number
     */
    int getCurrentLine() const { return current_line_; }

    /**
     * @brief Get the RINEX 4 STO/EOP/ION records parsed from this file.
     *
     * The sidecar retains the originating system-time fields and is kept
     * separate from NavigationData's broadcast ephemeris containers.
     */
    const rinex4::SystemData& rinex4SystemData() const {
        return rinex4_system_data_;
    }

private:
    std::ifstream file_;
    std::string filename_;
    RINEXHeader header_;
    int current_line_ = 0;
    std::size_t malformed_epochs_ = 0;
    std::size_t malformed_values_ = 0;
    // seekTo() back over epochs already read (the --combined backward pass):
    // their problems were reported (and counted) when first read.
    bool replaying_ = false;
    std::streampos replay_end_ = std::streampos(-1);  // -1: the whole file was read
    bool isReplaying();
    void reportMalformedEpoch(int line_number);
    void reportMalformedValue(const std::string& value);
    bool header_read_ = false;
    bool qzss_prefer_l1l_ = false;
    bool qzss_prefer_l5_secondary_ = false;
    bool preserve_additional_frequency_bands_ = false;
    bool source_header_tracking_filter_ = false;
    bool last_rinex4_epoch_was_event_ = false;
    // Set by parseObservationEpochV2 when the record just consumed was a
    // RINEX 2.x event/special record (epoch flags 2-6) rather than an
    // observation epoch; readObservationEpoch then keeps scanning.
    bool last_rinex2_epoch_was_event_ = false;
    rinex4::SystemData rinex4_system_data_;

    // State for parsing RINEX 3/4 "SYS / # / OBS TYPES" records that span
    // continuation lines (systems with more than 13 observation types, e.g.
    // GPS=22 or QZSS=24). Tracks the system whose type list is still being
    // filled so that continuation lines (blank system column) append correctly.
    char obs_type_sys_ = ' ';
    int obs_type_expected_ = 0;

    /**
     * @brief Parse header line
     */
    bool parseHeaderLine(const std::string& line, RINEXHeader& header);
    
    /**
     * @brief Parse observation epoch (RINEX 2.x)
     *
     * Handles the fixed-width 2.x epoch record: continuation satellite lines
     * (12 satellites per line), the 'G'/'R'/'E'/'S'/'J'/'C' system letters
     * (blank = GPS; unknown letters are consumed but dropped) and epoch
     * flags 2-6 (special records / cycle-slip records are consumed and never
     * emitted as observations).
     */
    bool parseObservationEpochV2(const std::string& line, ObservationData& obs_data);

    /// Read one line and strip a trailing '\r' (RINEX 2.x CRLF files).
    bool readLineStripCr(std::string& line);
    
    /**
     * @brief Parse observation epoch (RINEX 3.x)
     */
    bool parseObservationEpochV3(const std::string& line, ObservationData& obs_data);

    /**
     * @brief Parse a RINEX 4 observation/event epoch.
     */
    bool parseObservationEpochV4(const std::string& line, ObservationData& obs_data);

    /**
     * @brief Parse one satellite record using the shared RINEX 3/4 selection
     * policy.  Strict mode is used for RINEX 4 so truncated rows cannot be
     * reported as a partial successful epoch.
     */
    bool parseObservationSatelliteRecord(const std::string& sat_line,
                                         ObservationData& obs_data,
                                         bool strict);

    /**
     * @brief Read and parse the declared satellite records.
     */
    bool parseObservationRows(int num_sats,
                              ObservationData& obs_data,
                              bool strict);
    
    /**
     * @brief Parse navigation message
     */
    bool parseNavigationMessage(const std::vector<std::string>& lines, Ephemeris& eph);

    /**
     * @brief Read RINEX 4 navigation data records after the file header.
     */
    bool readRinex4NavigationData(NavigationData& nav_data);

    /**
     * @brief Ephemeris (with cnav_data) from a RINEX 4 CNAV / CNV2 / B-CNAV record.
     *
     * Times are converted to GPST (BeiDou: BDT + 14 s); GPS / QZSS toe = toc.
     */
    Ephemeris cnavEphemerisFromRecord(const rinex4::CnavEphemerisRecord& record);
    
    /**
     * @brief Parse time string
     */
    GNSSTime parseTime(const std::string& time_str, double version);
    
    /**
     * @brief Parse satellite ID
     */
    SatelliteId parseSatelliteId(const std::string& sat_str, double version);
    
    /**
     * @brief Read line from file
     */
    bool readLine(std::string& line);
};

/**
 * @brief Canonical RINEX 3 tracking code ("1C", "2X", ...) used by the writer
 * when an observation does not carry its own tracking code.
 *
 * The result is the inverse of the reader's SignalType mapping, so the code
 * written for a signal reads back as the same SignalType wherever the
 * reader can tell the signals apart.  Per band the attribute follows the
 * RTKLIB/convbin convention for a signal whose exact tracking mode is not
 * known: "C" for civil C/A codes, "X" for combined data+pilot signals and
 * "I" for BeiDou B1I/B2I/B3I.  Returns an empty string when the
 * (system, signal) pair has no RINEX representation.
 */
std::string defaultRinexTrackingCode(GNSSSystem system, SignalType signal);

/// One value RINEXWriter writes for a satellite: tracking code ("1C"), kind
/// (0 code, 1 phase, 2 Doppler, 3 C/N0), the value and the phase LLI.
struct RinexObservationValue {
    std::string code;
    int kind = 0;
    double value = 0.0;
    int lli = 0;
};

/**
 * @brief The values RINEXWriter::writeObservationEpoch() writes for one epoch.
 *
 * By satellite, with the writer's tracking-code resolution (observation types,
 * rinex_tracking_observations, defaultRinexTrackingCode()) and before the
 * fixed-width formatting. GLONASS FDMA channels go to `glonass_channels` when
 * it is given.
 */
std::map<SatelliteId, std::vector<RinexObservationValue>> rinexObservationValues(
    const ObservationData& obs_data, std::map<SatelliteId, int>* glonass_channels = nullptr);

/// RINEXWriter's column order of two tracking codes of one system: band, then
/// the library's attribute priority, then the attribute letter.
bool rinexTrackingCodeLess(GNSSSystem system, const std::string& a, const std::string& b);

/**
 * @brief RINEX file writer
 *
 * Observation files are written as RINEX 3.04 mixed ("M") files.  The
 * SYS / # / OBS TYPES header, TIME OF FIRST OBS and GLONASS SLOT / FRQ # can
 * only be known once all epochs have been seen, so createObservationFile()
 * opens (and truncates) the file but writeObservationEpoch() only buffers a
 * compact copy of each epoch.  The complete file - header followed by the
 * epochs, sorted by time - is written by close() (also called by the
 * destructor) and, for long or live recordings, snapshotted periodically
 * (see setCheckpointInterval()).  Epochs with identical timestamps are
 * merged, so the per-system epochs of an RTCM MSM stream end up as one RINEX
 * epoch.
 *
 * Navigation files are written immediately, message by message.
 */
class RINEXWriter {
public:
    RINEXWriter();
    ~RINEXWriter();
    RINEXWriter(const RINEXWriter&) = delete;
    RINEXWriter& operator=(const RINEXWriter&) = delete;
    
    /**
     * @brief Create observation file
     *
     * Only descriptive header fields are used (program, run_by, date,
     * marker, observer, agency, receiver, antenna, approximate position,
     * antenna delta, interval and GLONASS frequency channels).  Observation
     * types and the time of the first observation are derived from the
     * epochs passed to writeObservationEpoch().
     */
    bool createObservationFile(const std::string& filename,
                             const RINEXReader::RINEXHeader& header);
    
    /**
     * @brief Create navigation file
     */
    bool createNavigationFile(const std::string& filename,
                            const RINEXReader::RINEXHeader& header);

    /**
     * @brief Create navigation file with a GPS Klobuchar set in the header
     *
     * Writes the `GPSA` / `GPSB` IONOSPHERIC CORR lines (RINEX 3, 4 x E12.4)
     * when `klobuchar.valid`; otherwise identical to the two-argument overload.
     */
    bool createNavigationFile(const std::string& filename,
                            const RINEXReader::RINEXHeader& header,
                            const IonosphereModel& klobuchar);
    
    /**
     * @brief Write observation epoch
     *
     * Buffers the epoch; nothing reaches the file until close().
     */
    bool writeObservationEpoch(const ObservationData& obs_data);
    
    /**
     * @brief Write navigation message
     */
    bool writeNavigationMessage(const Ephemeris& eph);
    
    /**
     * @brief Seconds between on-disk snapshots of the buffered observation file
     * (default 5; negative disables; 0 snapshots after every epoch).
     *
     * A snapshot rewrites the complete file atomically (<file>.tmp then
     * rename), so an interrupted live conversion still leaves a valid RINEX
     * file holding everything up to the last snapshot.  The effective
     * interval backs off to at least 20x the time a snapshot takes, which
     * bounds the overhead for long recordings.  Call before
     * createObservationFile() or at any time afterwards.
     */
    void setCheckpointInterval(double seconds);

    /**
     * @brief Set the observation header's APPROX POSITION XYZ (ECEF, m).
     *
     * The observation file is written by close() (and by snapshots), so this
     * may be called after epochs were buffered, e.g. once a converter has
     * decoded the station position from the stream.
     */
    void setApproximatePosition(const Vector3d& position_ecef);

    /**
     * @brief Finish the file (writes the buffered observation file) and
     * close it.  Returns false if the file could not be written completely.
     */
    bool close();

private:
    struct ObservationBuffer;

    std::ofstream file_;
    RINEXReader::RINEXHeader header_;
    IonosphereModel header_klobuchar_;
    std::unique_ptr<ObservationBuffer> observation_buffer_;
    double checkpoint_interval_s_ = 5.0;
    
    /**
     * @brief Write header
     */
    bool writeHeader(const RINEXReader::RINEXHeader& header);
    
    /**
     * @brief Format time string
     */
    std::string formatTime(const GNSSTime& time, double version);
    
    /**
     * @brief Format satellite ID
     */
    std::string formatSatelliteId(const SatelliteId& sat, double version);
};

} // namespace io
} // namespace libgnss
