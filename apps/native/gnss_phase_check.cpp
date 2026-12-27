// Is a wrong FIX wrong, or the reference it is compared with?
//
// At the true position the rover - base carrier phases of all satellites agree
// modulo whole cycles (libgnss::PhaseCoherence). That needs neither integers
// nor a solver, so it judges the reference trajectory and the FIX by the same
// measure. A FIX fits its own phases to some degree even when it is wrong;
// for the seconds with a wrong FIX the best position is therefore also searched
// for, in equal cubes around the FIX and around the reference.
// See docs/reference_phase_check.md.
#include "cli_numbers.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <libgnss++/algorithms/phase_coherence.hpp>
#include <libgnss++/core/coordinates.hpp>
#include <libgnss++/core/navigation.hpp>
#include <libgnss++/core/solution.hpp>
#include <libgnss++/io/rinex.hpp>

namespace {

using libgnss::Vector3d;

constexpr double kSameEpochS = 0.05;
constexpr double kStretchGapS = 5.5;     // wrong FIX closer than this are one stretch
constexpr double kPeakMatchM = 0.15;
constexpr double kVerdictMargin = 0.10;

struct Options {
    std::string rover, base, nav, reference, pos, out;
    Vector3d base_ecef = Vector3d::Zero();
    bool has_base_ecef = false;
    double wrong_m = 0.5;
    double mask_deg = 15.0;
    double radius_m = 1.5;
    int min_phases = 16;
    bool quiet = false;
};

void printUsage(const char* program) {
    std::cout
        << "Usage: " << program
        << " --rover <obs> --base <obs> --nav <nav> --reference <csv> --pos <solution.pos>\n"
        << "       [options]\n"
        << "Checks a reference trajectory, and the FIX of a solution that disagree with it,\n"
        << "against the carrier phases: at the true position the rover - base phases of all\n"
        << "satellites agree modulo whole cycles (coherence, 0 to 1). Once a second; short\n"
        << "baselines only.\n"
        << "Options:\n"
        << "  --out <csv>                One row per second\n"
        << "  --base-ecef <x> <y> <z>    Base position (default: the RINEX header's\n"
        << "                             APPROX POSITION XYZ, which must be exact)\n"
        << "  --wrong <m>                A FIX farther than this from the reference counts as\n"
        << "                             wrong (3D, default: 0.5)\n"
        << "  --search-radius <m>        Half width of the cubes searched around a wrong FIX and\n"
        << "                             the reference, 0..3 (default: 1.5; 0: no search, and\n"
        << "                             no verdicts)\n"
        << "  --min-phases <n>           Seconds with fewer phases are not judged (default: 16)\n"
        << "  --elevation-mask-deg <deg> (default: 15)\n"
        << "  --quiet                    No summary\n"
        << "Reference CSV: header line, then GPS TOW in column 1 and ECEF X Y Z in 6 to 8\n"
        << "(PPC-Dataset, `gnss city-rtk-sim`).\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program);
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto text = [&]() -> std::string {
            if (i + 1 >= argc) argumentError(arg + " needs a value", argv[0]);
            return argv[++i];
        };
        const auto number = [&]() { return libgnss_apps::optionDouble(arg, text()); };
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--rover") {
            o.rover = text();
        } else if (arg == "--base") {
            o.base = text();
        } else if (arg == "--nav") {
            o.nav = text();
        } else if (arg == "--reference") {
            o.reference = text();
        } else if (arg == "--pos") {
            o.pos = text();
        } else if (arg == "--out") {
            o.out = text();
        } else if (arg == "--base-ecef") {
            for (int k = 0; k < 3; ++k) o.base_ecef(k) = number();
            o.has_base_ecef = true;
        } else if (arg == "--wrong") {
            o.wrong_m = number();
        } else if (arg == "--search-radius") {
            o.radius_m = number();
        } else if (arg == "--min-phases") {
            o.min_phases = libgnss_apps::optionInt(arg, text());
        } else if (arg == "--elevation-mask-deg") {
            o.mask_deg = number();
        } else if (arg == "--quiet") {
            o.quiet = true;
        } else {
            argumentError("unknown argument " + arg, argv[0]);
        }
    }
    if (o.rover.empty() || o.base.empty() || o.nav.empty() || o.reference.empty() ||
        o.pos.empty()) {
        argumentError("--rover, --base, --nav, --reference and --pos are required", argv[0]);
    }
    if (!(o.wrong_m > 0.0)) argumentError("--wrong must be > 0", argv[0]);
    if (!(o.radius_m >= 0.0 && o.radius_m <= 3.0)) {
        argumentError("--search-radius must be 0..3", argv[0]);
    }
    if (o.min_phases < 3) argumentError("--min-phases must be at least 3", argv[0]);
    if (!(o.mask_deg >= 0.0 && o.mask_deg < 90.0)) {
        argumentError("--elevation-mask-deg must be 0..90", argv[0]);
    }
    return o;
}

/// The entry of a map keyed by time of week that is nearest to `tow`, or end().
template <typename Map>
typename Map::const_iterator nearest(const Map& map, double tow) {
    auto it = map.lower_bound(tow - kSameEpochS);
    auto best = map.end();
    for (; it != map.end() && it->first <= tow + kSameEpochS; ++it) {
        if (best == map.end() || std::abs(it->first - tow) < std::abs(best->first - tow)) best = it;
    }
    return best;
}

std::map<double, Vector3d> readReference(const std::string& path) {
    std::ifstream in(path);
    std::map<double, Vector3d> out;
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
        std::vector<double> v;
        std::stringstream cells(line);
        std::string cell;
        try {
            while (v.size() < 8 && std::getline(cells, cell, ',')) v.push_back(std::stod(cell));
        } catch (const std::exception&) {
            continue;
        }
        if (v.size() == 8) out[v[0]] = Vector3d(v[5], v[6], v[7]);
    }
    return out;
}

double median(std::vector<double> v) {
    if (v.empty()) return std::nan("");
    const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
}

struct Second {
    double tow = 0.0;
    int phases = 0;
    Vector3d reference = Vector3d::Zero();
    double reference_coherence = 0.0;
    bool has_solution = false;
    bool fixed = false;
    Vector3d solution = Vector3d::Zero();
    double solution_coherence = 0.0;
    bool wrong = false;
    bool searched = false;
    libgnss::PhaseCoherence::Peak peak;

    bool peakAt(const Vector3d& p) const {
        return searched && (peak.ecef - p).norm() <= kPeakMatchM;
    }
};

/// Which of the two is wrong over a stretch: the one with the lower coherence,
/// if the free search also ends at the other one. Rule fixed on the GICI runs.
struct Verdict {
    int n = 0, at_fix = 0, at_reference = 0;
    double error = 0.0, fix = 0.0, reference = 0.0;
    std::string text = "unclear";
};

Verdict judge(const std::vector<const Second*>& stretch) {
    Verdict v;
    std::vector<double> error, fix, reference;
    for (const Second* s : stretch) {
        error.push_back((s->solution - s->reference).norm());
        fix.push_back(s->solution_coherence);
        reference.push_back(s->reference_coherence);
        v.at_fix += s->peakAt(s->solution) ? 1 : 0;
        v.at_reference += s->peakAt(s->reference) ? 1 : 0;
    }
    v.n = static_cast<int>(stretch.size());
    v.error = median(error);
    v.fix = median(fix);
    v.reference = median(reference);
    const auto better = [&](double a, double b, int peaks_a, int peaks_b) {
        return v.n >= 3 && a >= b + kVerdictMargin && 3 * peaks_a >= v.n && peaks_a >= 3 * peaks_b;
    };
    if (better(v.fix, v.reference, v.at_fix, v.at_reference)) {
        v.text = "reference";
    } else if (better(v.reference, v.fix, v.at_reference, v.at_fix)) {
        v.text = "fix";
    }
    return v;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const Options o = parseArguments(argc, argv);
        const auto fail = [](const std::string& what) {
            std::cerr << "Error: " << what << "\n";
            return 1;
        };
        libgnss::NavigationData nav;
        libgnss::io::RINEXReader nav_reader;
        if (!nav_reader.open(o.nav) || !nav_reader.readNavigationData(nav)) {
            return fail("cannot read navigation file " + o.nav);
        }
        const auto reference = readReference(o.reference);
        if (reference.empty()) return fail("cannot read a reference from " + o.reference);
        libgnss::Solution solution;
        if (!solution.loadFromFile(o.pos) || solution.isEmpty()) {
            return fail("cannot read solutions from " + o.pos);
        }
        std::map<double, const libgnss::PositionSolution*> positions;
        for (const auto& s : solution.solutions) positions[s.time.tow] = &s;

        const auto wholeSecond = [](double tow) {
            return std::abs(tow - std::round(tow)) <= kSameEpochS;
        };
        libgnss::io::RINEXReader::RINEXHeader header;
        libgnss::ObservationData epoch;
        std::map<double, libgnss::ObservationData> base;
        Vector3d base_ecef = o.base_ecef;
        {
            libgnss::io::RINEXReader reader;
            if (!reader.open(o.base) || !reader.readHeader(header)) {
                return fail("cannot read base observations " + o.base);
            }
            if (!o.has_base_ecef) {
                if (!header.has_approximate_position) {
                    return fail("no APPROX POSITION XYZ in " + o.base + "; give --base-ecef");
                }
                base_ecef = header.approximate_position;
            }
            while (reader.readObservationEpoch(epoch)) {
                if (wholeSecond(epoch.time.tow)) base[epoch.time.tow] = epoch;
            }
        }
        libgnss::io::RINEXReader reader;
        if (!reader.open(o.rover) || !reader.readHeader(header)) {
            return fail("cannot read rover observations " + o.rover);
        }

        std::vector<Second> seconds;
        while (reader.readObservationEpoch(epoch)) {
            const double tow = epoch.time.tow;
            if (!wholeSecond(tow)) continue;
            const auto b = nearest(base, tow);
            const auto ref = nearest(reference, tow);
            if (b == base.end() || ref == reference.end()) continue;
            const libgnss::PhaseCoherence phases(epoch, b->second, nav, base_ecef, ref->second,
                                                 o.mask_deg);
            Second s;
            s.tow = tow;
            s.phases = phases.phases();
            s.reference = ref->second;
            s.reference_coherence = phases.at(s.reference);
            const auto p = nearest(positions, tow);
            if (p != positions.end()) {
                s.has_solution = true;
                s.fixed = p->second->status == libgnss::SolutionStatus::FIXED;
                s.solution = p->second->position_ecef;
                s.solution_coherence = phases.at(s.solution);
                const double error = (s.solution - s.reference).norm();
                s.wrong = s.fixed && error > o.wrong_m;
                if (s.wrong && s.phases >= o.min_phases && o.radius_m > 0.0) {
                    s.searched = true;
                    s.peak = phases.search(s.reference, o.radius_m);
                    const auto other = phases.search(s.solution, o.radius_m);
                    if (other.value > s.peak.value) s.peak = other;
                }
            }
            seconds.push_back(s);
        }
        if (seconds.empty()) return fail("rover, base and reference have no second in common");

        if (!o.out.empty()) {
            std::ofstream out(o.out);
            if (!out) return fail("cannot write " + o.out);
            out << "tow,phases,ref_coherence,status,error_m,east_m,north_m,up_m,"
                   "coherence,peak_east_m,peak_north_m,peak_up_m,peak_coherence\n"
                << std::fixed;
            for (const auto& s : seconds) {
                double lat = 0.0, lon = 0.0, h = 0.0;
                libgnss::ecef2geodetic(s.reference, lat, lon, h);
                const auto enu = [&](const Vector3d& p) {
                    const Vector3d d = libgnss::ecef2enu(p - s.reference, lat, lon);
                    out << std::setprecision(3) << ',' << d.x() << ',' << d.y() << ',' << d.z();
                };
                out << std::setprecision(1) << s.tow << ',' << s.phases << std::setprecision(3) << ','
                    << s.reference_coherence;
                if (s.has_solution) {
                    out << ',' << (s.fixed ? "FIX" : "other") << ','
                        << (s.solution - s.reference).norm();
                    enu(s.solution);
                    out << ',' << s.solution_coherence;
                } else {
                    out << ",,,,,,";
                }
                if (s.searched) {
                    enu(s.peak.ecef);
                    out << ',' << s.peak.value;
                } else {
                    out << ",,,,";
                }
                out << '\n';
            }
            if (!out) return fail("cannot write " + o.out);
        }
        if (o.quiet) return 0;

        std::vector<double> agreed_fix, agreed_reference;
        for (const auto& s : seconds) {
            if (s.fixed && s.phases >= o.min_phases && (s.solution - s.reference).norm() <= 0.2) {
                agreed_fix.push_back(s.solution_coherence);
                agreed_reference.push_back(s.reference_coherence);
            }
        }
        std::cout << std::fixed << std::setprecision(2) << "seconds: " << seconds.size()
                  << ", coherence where they agree within 0.2 m: fix=" << median(agreed_fix)
                  << " reference=" << median(agreed_reference) << "\n";

        std::vector<std::vector<const Second*>> stretches;
        for (const auto& s : seconds) {
            if (!s.searched) continue;
            if (stretches.empty() || s.tow - stretches.back().back()->tow > kStretchGapS) stretches.emplace_back();
            stretches.back().push_back(&s);
        }
        std::map<std::string, int> total{{"reference", 0}, {"fix", 0}, {"unclear", 0}};
        std::vector<std::pair<double, double>> reference_wrong;
        for (const auto& stretch : stretches) {
            const Verdict v = judge(stretch);
            total[v.text] += v.n;
            const double begin = stretch.front()->tow;
            const double end = stretch.back()->tow;
            if (v.text == "reference") reference_wrong.emplace_back(begin - 0.5, end + 0.5);
            std::cout << "stretch: tow=" << std::setprecision(0) << begin << "-" << end
                      << " seconds=" << v.n << std::setprecision(2) << " error_m=" << v.error
                      << " coherence_fix=" << v.fix << " coherence_reference=" << v.reference
                      << " peak_at_fix=" << v.at_fix << " peak_at_reference=" << v.at_reference
                      << " wrong=" << v.text << "\n";
        }
        if (o.radius_m > 0.0) {
            const auto wrong_seconds = std::count_if(seconds.begin(), seconds.end(), [](const Second& s) { return s.wrong; });
            const int searched = total["reference"] + total["fix"] + total["unclear"];
            std::cout << "wrong FIX seconds: " << wrong_seconds << ", the reference is wrong in "
                      << total["reference"] << ", the FIX in " << total["fix"] << ", unclear "
                      << total["unclear"] << ", too few phases " << wrong_seconds - searched << "\n";
        }

        // Every epoch of the solution, not only the whole seconds. Only the
        // stretches where the reference is shown to be wrong are forgiven.
        std::size_t correct = 0, wrong = 0, forgiven = 0;
        for (const auto& [tow, p] : positions) {
            const auto ref = nearest(reference, tow);
            if (ref == reference.end() || p->status != libgnss::SolutionStatus::FIXED) continue;
            if ((p->position_ecef - ref->second).norm() <= o.wrong_m) {
                ++correct;
                continue;
            }
            ++wrong;
            forgiven += std::any_of(reference_wrong.begin(), reference_wrong.end(),
                                    [t = tow](const auto& w) { return t >= w.first && t <= w.second; });
        }
        const auto rate = [&](std::size_t n) {
            return correct + wrong == 0 ? 0.0 : 100.0 * static_cast<double>(n) / static_cast<double>(correct + wrong);
        };
        std::cout << "fix epochs: correct=" << correct << " wrong=" << wrong << " (" << rate(wrong)
                  << " %), of these not explained by the reference: " << wrong - forgiven << " ("
                  << rate(wrong - forgiven) << " %)\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
