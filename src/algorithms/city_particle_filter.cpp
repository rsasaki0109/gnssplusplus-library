#include <libgnss++/algorithms/city_particle_filter.hpp>

#include <libgnss++/core/coordinates.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace libgnss {

CityParticleFilter::CityParticleFilter(const models::CityModel& city,
                                       const CityParticleFilterConfig& config)
    : city_(city), config_(config), rng_(config.seed) {}

double CityParticleFilter::up(double x, double y) const {
    return cityAntennaUp(city_, config_.ranging, x, y);
}

CityParticleFilter::Particle CityParticleFilter::drawAround(double cx, double cy, double sigma) {
    std::normal_distribution<double> n(0.0, sigma);
    Particle p;
    // Street level only: retry a few times before giving up on a point.
    for (int i = 0; i < 20; ++i) {
        p.x = cx + n(rng_);
        p.y = cy + n(rng_);
        if (!city_.indoor(Vector3d(p.x, p.y, up(p.x, p.y)))) {
            break;
        }
    }
    return p;
}

CityParticleFilterResult CityParticleFilter::update(const ObservationData& obs,
                                                    const NavigationData& nav,
                                                    const Vector3d* spp_ecef,
                                                    const Vector3d* velocity_ecef) {
    CityParticleFilterResult result;
    const int n = std::max(10, config_.particles);
    Vector3d spp_enu = Vector3d::Zero();
    if (spp_ecef) {
        spp_enu = city_.toEnu(*spp_ecef);
    }

    if (!initialized_) {
        if (!spp_ecef) {
            return result;
        }
        particles_.clear();
        for (int i = 0; i < n; ++i) {
            particles_.push_back(drawAround(spp_enu.x(), spp_enu.y(), config_.init_sigma_m));
        }
        initialized_ = true;
    } else {
        // Predict: Doppler velocity, or a random walk.
        const double dt = std::clamp(obs.time - last_time_, 0.0, 30.0);
        double ve = 0.0;
        double vn = 0.0;
        double sigma = config_.walk_sigma_mps * dt;
        if (velocity_ecef && velocity_ecef->allFinite()) {
            const Vector3d v = ecef2enu(*velocity_ecef, city_.originLat(), city_.originLon());
            ve = v.x();
            vn = v.y();
            sigma = config_.velocity_sigma_mps * dt;
        }
        std::normal_distribution<double> noise(0.0, std::max(sigma, 0.2));
        for (auto& p : particles_) {
            p.x += ve * dt + noise(rng_);
            p.y += vn * dt + noise(rng_);
        }
        // A few fresh particles around SPP.
        if (spp_ecef && config_.reset_fraction > 0.0) {
            std::uniform_int_distribution<int> pick(0, n - 1);
            const int k = static_cast<int>(std::round(config_.reset_fraction * n));
            double mean_lw = 0.0;
            for (const auto& p : particles_) {
                mean_lw += p.log_weight / n;
            }
            for (int i = 0; i < k; ++i) {
                Particle fresh = drawAround(spp_enu.x(), spp_enu.y(), config_.reset_sigma_m);
                fresh.log_weight = mean_lw;
                particles_[static_cast<std::size_t>(pick(rng_))] = fresh;
            }
        }
    }
    last_time_ = obs.time;

    // Update.
    const CityRangingEpoch epoch(obs, nav, city_, config_.ranging, config_.cache_cell_m);
    result.satellites = static_cast<int>(epoch.satelliteCount());
    const double inv = 1.0 / (2.0 * config_.measurement_sigma_m * config_.measurement_sigma_m);
    double best = -std::numeric_limits<double>::infinity();
    bool any = false;
    for (auto& p : particles_) {
        const Vector3d at(p.x, p.y, up(p.x, p.y));
        const double c = epoch.cost(at);
        if (std::isfinite(c)) {
            p.log_weight -= c * inv;
            if (config_.shadow_weight > 0.0) {
                p.log_weight += config_.shadow_weight * epoch.shadowLogLikelihood(at);
            }
            if (spp_ecef && config_.spp_sigma_m > 0.0) {
                const double dx = p.x - spp_enu.x();
                const double dy = p.y - spp_enu.y();
                p.log_weight -= (dx * dx + dy * dy) /
                                (2.0 * config_.spp_sigma_m * config_.spp_sigma_m);
            }
            any = true;
        } else {
            p.log_weight = -std::numeric_limits<double>::infinity();
        }
        best = std::max(best, p.log_weight);
    }
    if (!any || !std::isfinite(best)) {
        // No usable measurement: keep the prediction, report nothing.
        if (!any && epoch.satelliteCount() >= 3) {
            initialized_ = false;  // every particle indoors or lost
        }
        for (auto& p : particles_) {
            if (!std::isfinite(p.log_weight)) {
                p.log_weight = 0.0;
            }
        }
        return result;
    }
    std::vector<double> w(particles_.size());
    double sum = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        w[i] = std::exp(particles_[i].log_weight - best);
        sum += w[i];
    }
    double mx = 0.0;
    double my = 0.0;
    double sum2 = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        w[i] /= sum;
        mx += w[i] * particles_[i].x;
        my += w[i] * particles_[i].y;
        sum2 += w[i] * w[i];
    }
    double var = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        var += w[i] * ((particles_[i].x - mx) * (particles_[i].x - mx) +
                       (particles_[i].y - my) * (particles_[i].y - my));
    }
    result.valid = true;
    result.enu = Vector3d(mx, my, up(mx, my));
    result.position_ecef = city_.toEcef(result.enu);
    result.spread_m = std::sqrt(var);
    result.effective_particles = 1.0 / sum2;

    // Systematic resampling when the weights have degenerated.
    if (result.effective_particles < 0.5 * n) {
        std::vector<Particle> next;
        next.reserve(particles_.size());
        std::uniform_real_distribution<double> u(0.0, 1.0 / n);
        double target = u(rng_);
        double acc = w[0];
        std::size_t j = 0;
        for (int i = 0; i < n; ++i) {
            while (target > acc && j + 1 < particles_.size()) {
                acc += w[++j];
            }
            Particle p = particles_[j];
            p.log_weight = 0.0;
            next.push_back(p);
            target += 1.0 / n;
        }
        particles_.swap(next);
    } else {
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            particles_[i].log_weight = std::log(std::max(w[i], 1e-300));
        }
    }
    return result;
}

}  // namespace libgnss
