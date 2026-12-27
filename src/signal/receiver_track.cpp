#include <libgnss++/signal/receiver_track.hpp>

#include <libgnss++/core/coordinates.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace libgnss {
namespace signal {
namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kRouteStepS = 0.1;
constexpr int kHalfWindowSteps = 5;  // 1 s moving average, applied twice

std::vector<Vector3d> movingAverage(const std::vector<Vector3d>& in) {
    std::vector<Vector3d> out(in.size());
    const int n = static_cast<int>(in.size());
    for (int i = 0; i < n; ++i) {
        Vector3d sum = Vector3d::Zero();
        for (int k = -kHalfWindowSteps; k <= kHalfWindowSteps; ++k) {
            sum += in[static_cast<std::size_t>(std::clamp(i + k, 0, n - 1))];
        }
        out[static_cast<std::size_t>(i)] = sum / (2.0 * kHalfWindowSteps + 1.0);
    }
    return out;
}

/// The fields of a CSV line as numbers; empty when one of them is not a number.
std::vector<double> numbers(const std::string& line) {
    std::vector<double> out;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
        std::istringstream in(field);
        double v = 0.0;
        if (!(in >> v) || !(in >> std::ws).eof() || !std::isfinite(v)) {
            return {};
        }
        out.push_back(v);
    }
    return out;
}

}  // namespace

ReceiverTrack::ReceiverTrack(std::vector<Knot> knots) : knots_(std::move(knots)) {
    if (knots_.size() < 2) {
        throw std::invalid_argument("receiver track: at least two points are needed");
    }
    if (knots_.front().t_s != 0.0) {
        throw std::invalid_argument("receiver track: the first point must be at 0 s");
    }
    const std::size_t n = knots_.size();
    std::vector<Vector3d> slope(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const double dt = knots_[i + 1].t_s - knots_[i].t_s;
        if (!(dt > 0.0)) {
            throw std::invalid_argument("receiver track: the times must increase");
        }
        slope[i] = (knots_[i + 1].ecef - knots_[i].ecef) / dt;
    }
    velocities_.resize(n);
    velocities_.front() = slope.front();
    velocities_.back() = slope.back();
    for (std::size_t i = 1; i + 1 < n; ++i) {
        // The parabola through three knots.
        const double before = knots_[i].t_s - knots_[i - 1].t_s;
        const double after = knots_[i + 1].t_s - knots_[i].t_s;
        velocities_[i] = (slope[i - 1] * after + slope[i] * before) / (before + after);
    }
}

ReceiverTrack ReceiverTrack::alongRoute(const std::vector<Vector3d>& points, double speed_mps) {
    if (!(speed_mps > 0.0)) {
        throw std::invalid_argument("receiver track: the speed must be positive");
    }
    std::vector<Vector3d> route;
    std::vector<double> along;
    for (const auto& p : points) {
        const double step = route.empty() ? 0.0 : (p - route.back()).norm();
        if (route.empty() || step > 1e-3) {
            along.push_back(route.empty() ? 0.0 : along.back() + step);
            route.push_back(p);
        }
    }
    const double length = along.empty() ? 0.0 : along.back();
    if (length < speed_mps * kRouteStepS) {
        throw std::invalid_argument("receiver track: the route is too short for the speed");
    }
    const int steps = static_cast<int>(std::floor(length / speed_mps / kRouteStepS + 1e-9));
    // The straight line goes on past both ends, so that the averaging does not
    // slow the receiver down there.
    const int margin = 2 * kHalfWindowSteps;
    std::vector<Vector3d> path;
    std::size_t leg = 0;
    for (int i = -margin; i <= steps + margin; ++i) {
        const double s = i * kRouteStepS * speed_mps;
        while (leg + 2 < route.size() && s > along[leg + 1]) {
            ++leg;
        }
        path.push_back(route[leg] + (route[leg + 1] - route[leg]) *
                                        ((s - along[leg]) / (along[leg + 1] - along[leg])));
    }
    path = movingAverage(movingAverage(path));
    std::vector<Knot> knots;
    for (int i = 0; i <= steps; ++i) {
        knots.push_back({i * kRouteStepS, path[static_cast<std::size_t>(i + margin)]});
    }
    return ReceiverTrack(std::move(knots));
}

ReceiverTrack ReceiverTrack::loadCsv(const std::string& path, double speed_mps,
                                     double default_height_m) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("receiver track: cannot read " + path);
    }
    const bool route = speed_mps > 0.0;
    std::vector<Knot> knots;
    std::string line;
    int line_number = 0;
    double start_s = 0.0;
    bool header_allowed = true;
    while (std::getline(in, line)) {
        ++line_number;
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }
        const auto v = numbers(line);
        if (v.empty() && header_allowed) {
            header_allowed = false;
            continue;
        }
        header_allowed = false;
        const std::size_t at = route ? 0 : 1;
        const bool size_ok = route ? (v.size() == 2 || v.size() == 3) : v.size() == 4;
        if (!size_ok || std::abs(v[at]) > 90.0 || std::abs(v[at + 1]) > 180.0) {
            throw std::invalid_argument("receiver track: " + path + " line " +
                                        std::to_string(line_number) + ": expected " +
                                        (route ? "lat,lon[,height]" : "time,lat,lon,height"));
        }
        const double h = v.size() > at + 2 ? v[at + 2] : default_height_m;
        if (knots.empty()) {
            start_s = v[0];
        }
        knots.push_back({route ? 0.0 : v[0] - start_s,
                         geodetic2ecef(v[at] * kDeg, v[at + 1] * kDeg, h)});
    }
    if (!route) {
        return ReceiverTrack(std::move(knots));
    }
    std::vector<Vector3d> points;
    for (const auto& k : knots) {
        points.push_back(k.ecef);
    }
    return alongRoute(points, speed_mps);
}

std::size_t ReceiverTrack::segment(double t_s) const {
    const auto it = std::upper_bound(knots_.begin(), knots_.end(), t_s,
                                     [](double t, const Knot& k) { return t < k.t_s; });
    const auto i = static_cast<std::size_t>(std::max<std::ptrdiff_t>(it - knots_.begin() - 1, 0));
    return std::min(i, knots_.size() - 2);
}

Vector3d ReceiverTrack::position(double t_s) const {
    if (t_s <= 0.0) {
        return knots_.front().ecef;
    }
    if (t_s >= duration()) {
        return knots_.back().ecef;
    }
    const std::size_t i = segment(t_s);
    const double dt = knots_[i + 1].t_s - knots_[i].t_s;
    const double u = (t_s - knots_[i].t_s) / dt;
    const Vector3d chord = knots_[i + 1].ecef - knots_[i].ecef;
    // Hermite cubic, written around the first knot to keep the precision.
    return knots_[i].ecef + chord * (u * u * (3.0 - 2.0 * u)) +
           velocities_[i] * (dt * u * (1.0 - u) * (1.0 - u)) -
           velocities_[i + 1] * (dt * u * u * (1.0 - u));
}

Vector3d ReceiverTrack::velocity(double t_s) const {
    if (t_s < 0.0 || t_s > duration()) {
        return Vector3d::Zero();
    }
    const std::size_t i = segment(t_s);
    const double dt = knots_[i + 1].t_s - knots_[i].t_s;
    const double u = (t_s - knots_[i].t_s) / dt;
    const Vector3d chord = knots_[i + 1].ecef - knots_[i].ecef;
    return chord * (6.0 * u * (1.0 - u) / dt) + velocities_[i] * ((1.0 - u) * (1.0 - 3.0 * u)) +
           velocities_[i + 1] * (u * (3.0 * u - 2.0));
}

}  // namespace signal
}  // namespace libgnss
