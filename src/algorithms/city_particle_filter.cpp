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

std::vector<double> CityParticleFilter::levels(double x, double y) const {
    std::vector<double> out{up(x, y)};
    if (config_.deck_levels) {
        for (double deck : city_.deckLevels(x, y)) {
            const double z = deck + config_.ranging.antenna_height_m;
            if (z > out.front() + 2.0) {
                out.push_back(z);
            }
        }
    }
    return out;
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
    CityParticleFilterResult result = updateImpl(obs, nav, spp_ecef, velocity_ecef);
    if (result.valid) {
        has_last_fix_ = true;
        last_fix_ecef_ = result.position_ecef;
    }
    return result;
}

CityParticleFilterResult CityParticleFilter::updateImpl(const ObservationData& obs,
                                                        const NavigationData& nav,
                                                        const Vector3d* spp_ecef,
                                                        const Vector3d* velocity_ecef) {
    CityParticleFilterResult result;
    // TDCP velocity since the last epoch, from the last fix (or SPP).
    CarrierVelocity::Result carrier;
    if (config_.carrier_velocity_sigma_mps > 0.0 && (has_last_fix_ || spp_ecef)) {
        carrier = carrier_.update(obs, nav, has_last_fix_ ? last_fix_ecef_ : *spp_ecef);
    }
    const int n = std::max(10, config_.particles);
    Vector3d spp_enu = Vector3d::Zero();
    if (spp_ecef) {
        spp_enu = city_.toEnu(*spp_ecef);
    }

    double step_dt = 0.0;
    const bool first = !initialized_;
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
        step_dt = dt;
        double ve = 0.0;
        double vn = 0.0;
        double sigma = config_.walk_sigma_mps * dt;
        bool moved = false;
        if (carrier.ok) {
            const Vector3d v =
                ecef2enu(carrier.velocity_ecef, city_.originLat(), city_.originLon());
            ve = v.x();
            vn = v.y();
            sigma = std::max(config_.carrier_velocity_sigma_mps, carrier.sigma_mps) * dt;
            result.carrier_velocity = true;
            moved = true;
        } else if (velocity_ecef && velocity_ecef->allFinite()) {
            const Vector3d v = ecef2enu(*velocity_ecef, city_.originLat(), city_.originLon());
            ve = v.x();
            vn = v.y();
            sigma = config_.velocity_sigma_mps * dt;
            moved = true;
        } else if (config_.hold_velocity_s > 0.0 && has_last_velocity_ &&
                   obs.time - last_velocity_time_ <= config_.hold_velocity_s) {
            ve = last_ve_;
            vn = last_vn_;
            sigma = config_.velocity_sigma_mps * dt;
        }
        if (moved) {
            has_last_velocity_ = true;
            last_ve_ = ve;
            last_vn_ = vn;
            last_velocity_time_ = obs.time;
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

    // Does the map contradict the signals here? Then coast.
    // Under a structure: the signals say almost nothing is in view, and so
    // does the map where the particles are. The ranging is then all
    // diffracted or reflected; coast on the velocity instead.
    if (!first && config_.coast_when_blocked && coasted_s_ + step_dt <= config_.coast_max_s &&
        epoch.strongSignalCount() < config_.coast_min_strong) {
        std::vector<int> los;
        los.reserve(particles_.size());
        // At street level: weak signals already rule out a deck in the open.
        for (const auto& p : particles_) {
            los.push_back(epoch.lineOfSightCount(Vector3d(p.x, p.y, up(p.x, p.y))));
        }
        std::nth_element(los.begin(), los.begin() + static_cast<std::ptrdiff_t>(los.size() / 2),
                         los.end());
        if (los[los.size() / 2] <= config_.coast_max_los) {
            double top = -std::numeric_limits<double>::infinity();
            for (const auto& p : particles_) {
                top = std::max(top, p.log_weight);
            }
            double wsum = 0.0;
            double mx = 0.0;
            double my = 0.0;
            for (const auto& p : particles_) {
                const double w = std::exp(p.log_weight - top);
                wsum += w;
                mx += w * p.x;
                my += w * p.y;
            }
            mx /= wsum;
            my /= wsum;
            double var = 0.0;
            double sum2 = 0.0;
            for (const auto& p : particles_) {
                const double w = std::exp(p.log_weight - top) / wsum;
                var += w * ((p.x - mx) * (p.x - mx) + (p.y - my) * (p.y - my));
                sum2 += w * w;
            }
            coasted_s_ += step_dt;
            result.valid = true;
            result.coasting = true;
            result.enu = Vector3d(mx, my, up(mx, my));
            result.position_ecef = city_.toEcef(result.enu);
            result.spread_m = std::sqrt(var);
            result.effective_particles = 1.0 / sum2;
            return result;
        }
    }
    coasted_s_ = 0.0;

    const double inv = 1.0 / (2.0 * config_.measurement_sigma_m * config_.measurement_sigma_m);
    // How much the SPP fix counts this epoch.
    double open_sigma = 0.0;
    if (spp_ecef && config_.spp_open_sigma_m > 0.0) {
        const double f = epoch.strongSignalFraction();
        if (f >= 0.7) {
            open_sigma = config_.spp_open_sigma_m * std::pow(10.0, std::max(0.0, 0.9 - f) / 0.2);
        }
    }
    result.spp_sigma_m = open_sigma;
    double best = -std::numeric_limits<double>::infinity();
    bool any = false;
    for (auto& p : particles_) {
        // The antenna level (street, or a deck above it) that fits best.
        double c = std::numeric_limits<double>::infinity();
        double gain = -std::numeric_limits<double>::infinity();
        for (double z : levels(p.x, p.y)) {
            const Vector3d at(p.x, p.y, z);
            const double cz = epoch.cost(at);
            if (!std::isfinite(cz)) {
                continue;
            }
            double g = -cz * inv;
            if (config_.shadow_weight > 0.0) {
                g += config_.shadow_weight * epoch.shadowLogLikelihood(at);
            }
            if (g > gain) {
                gain = g;
                c = cz;
                p.z = z;
            }
        }
        if (std::isfinite(c)) {
            p.log_weight += gain;
            if (open_sigma > 0.0) {
                const double dx = p.x - spp_enu.x();
                const double dy = p.y - spp_enu.y();
                p.log_weight -= std::min((dx * dx + dy * dy) / (2.0 * open_sigma * open_sigma), 4.5);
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
    double mz = 0.0;
    double sum2 = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        w[i] /= sum;
        mx += w[i] * particles_[i].x;
        my += w[i] * particles_[i].y;
        mz += w[i] * particles_[i].z;
        sum2 += w[i] * w[i];
    }
    double var = 0.0;
    for (std::size_t i = 0; i < particles_.size(); ++i) {
        var += w[i] * ((particles_[i].x - mx) * (particles_[i].x - mx) +
                       (particles_[i].y - my) * (particles_[i].y - my));
    }
    result.valid = true;
    result.enu = Vector3d(mx, my, mz);
    result.spread_m = std::sqrt(var);
    result.effective_particles = 1.0 / sum2;
    if (config_.refine_max_shift_m > 0.0) {
        Vector3d refined;
        if (epoch.refine(result.enu, &refined)) {
            const double shift = std::hypot(refined.x() - mx, refined.y() - my);
            if (shift < std::max(config_.refine_max_shift_m, 2.0 * result.spread_m)) {
                result.enu.x() = refined.x();
                result.enu.y() = refined.y();
                result.refined = true;
            }
        }
    }
    if (result.refined && config_.refine_feed_sigma_m > 0.0) {
        // The polished fix as a measurement for the particles, capped like
        // the SPP term.
        const double k = 1.0 / (2.0 * config_.refine_feed_sigma_m * config_.refine_feed_sigma_m);
        double total = 0.0;
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            const double dx = particles_[i].x - result.enu.x();
            const double dy = particles_[i].y - result.enu.y();
            w[i] *= std::exp(-std::min((dx * dx + dy * dy) * k, 4.5));
            total += w[i];
        }
        double s2 = 0.0;
        double fx = 0.0;
        double fy = 0.0;
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            w[i] /= total;
            s2 += w[i] * w[i];
            fx += w[i] * particles_[i].x;
            fy += w[i] * particles_[i].y;
        }
        double fvar = 0.0;
        for (std::size_t i = 0; i < particles_.size(); ++i) {
            fvar += w[i] * ((particles_[i].x - fx) * (particles_[i].x - fx) +
                            (particles_[i].y - fy) * (particles_[i].y - fy));
        }
        result.spread_m = std::sqrt(fvar);
        result.effective_particles = 1.0 / s2;
    }
    result.position_ecef = city_.toEcef(result.enu);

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
