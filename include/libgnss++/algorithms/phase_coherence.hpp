#pragma once

#include <vector>

#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/observation.hpp>
#include <libgnss++/core/types.hpp>

namespace libgnss {

/// How well the rover - base carrier phases of one epoch agree at a position,
/// modulo whole cycles (the ambiguity function): the mean over the signals of
/// |sum over satellites of exp(2 pi i (phase - range / wavelength))|, 1 for
/// perfect agreement. It needs no integers and no filter, so it can judge a FIX
/// and a reference trajectory alike. Unrelated phases of n satellites give
/// about 0.9 / sqrt(n), not 0. An error of 0.1 m already spoils the agreement:
/// a low value says that a position is not exact, not how wrong it is.
///
/// Short baselines only: troposphere and ionosphere are taken as common.
class PhaseCoherence {
public:
    /// `near`: a position within some 10 m of those to be judged.
    /// GLONASS is left out (its wavelengths differ between satellites).
    PhaseCoherence(const ObservationData& rover, const ObservationData& base,
                   const NavigationData& nav, const Vector3d& base_ecef, const Vector3d& near,
                   double elevation_mask_deg = 15.0);

    /// Phases used: those of signals with at least three satellites.
    int phases() const { return static_cast<int>(rows_.size()); }

    double at(const Vector3d& ecef) const;

    struct Peak {
        Vector3d ecef = Vector3d::Zero();
        double value = -1.0;
    };
    /// Best position in a cube of +-radius_m around `center` (3 cm grid, then 1 cm).
    Peak search(const Vector3d& center, double radius_m) const;

private:
    struct Row {
        int signal = 0;
        double cycles = 0.0;  ///< phase - range / wavelength at near_
        Vector3d slope = Vector3d::Zero();  ///< cycles per metre of position
    };
    Peak searchGrid(const Vector3d& center, int half_steps, double step_m) const;

    std::vector<Row> rows_;  ///< sorted by signal
    int signals_ = 0;
    Vector3d near_;
};

/// Share of the satellites in view (tracked by both receivers above the mask, not
/// GLONASS) whose carrier phase and code both agree with a FIX at `position`:
/// phase within 0.15 cycles of the mean of its signal, code within 3 m of the
/// median, each on more than half of the satellite's signals. NaN when no signal
/// has three satellites.
///
/// A filter that drops observations as outliers can hold a FIX metres off with the
/// few satellites that are left; this counts the dropped ones too. `base` may be
/// up to about a second older than `rover` if its time says so.
double satelliteAgreement(const ObservationData& rover, const ObservationData& base,
                          const NavigationData& nav, const Vector3d& base_ecef,
                          const Vector3d& position, double elevation_mask_deg = 15.0);

}  // namespace libgnss
