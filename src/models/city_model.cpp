#include <libgnss++/models/city_model.hpp>

#include <libgnss++/core/coordinates.hpp>

#include <algorithm>
#include <array>
#include <functional>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

namespace libgnss {
namespace models {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-6;

// Newell's polygon normal (unnormalised).
Vector3d polygonNormal(const std::vector<Vector3d>& ring) {
    Vector3d n = Vector3d::Zero();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vector3d& a = ring[i];
        const Vector3d& b = ring[(i + 1) % ring.size()];
        n.x() += (a.y() - b.y()) * (a.z() + b.z());
        n.y() += (a.z() - b.z()) * (a.x() + b.x());
        n.z() += (a.x() - b.x()) * (a.y() + b.y());
    }
    return n;
}

// Ear-clipping triangulation of a planar polygon (any orientation, simple,
// possibly non-convex): index triples into `ring`. Falls back to a fan for
// what it cannot clip (degenerate input).
std::vector<std::array<std::size_t, 3>> triangulate(const std::vector<Vector3d>& ring, const Vector3d& normal) {
    std::vector<std::array<std::size_t, 3>> out;
    const std::size_t n = ring.size();
    if (n < 3) {
        return out;
    }
    // Project on the plane of the two axes the normal is least along.
    int drop = 0;
    if (std::abs(normal.y()) > std::abs(normal(drop))) drop = 1;
    if (std::abs(normal.z()) > std::abs(normal(drop))) drop = 2;
    const int ax = drop == 0 ? 1 : 0;
    const int ay = drop == 2 ? 1 : 2;
    std::vector<double> x(n), y(n);
    double area = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        x[i] = ring[i](ax);
        y[i] = ring[i](ay);
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t j = (i + 1) % n;
        area += x[i] * y[j] - x[j] * y[i];
    }
    const double sign = area >= 0.0 ? 1.0 : -1.0;
    const auto cross = [&](std::size_t a, std::size_t b, std::size_t c) {
        return sign * ((x[b] - x[a]) * (y[c] - y[a]) - (y[b] - y[a]) * (x[c] - x[a]));
    };
    std::vector<std::size_t> idx(n);
    for (std::size_t i = 0; i < n; ++i) idx[i] = i;
    while (idx.size() > 3) {
        bool clipped = false;
        for (std::size_t k = 0; k < idx.size(); ++k) {
            const std::size_t a = idx[(k + idx.size() - 1) % idx.size()];
            const std::size_t b = idx[k];
            const std::size_t c = idx[(k + 1) % idx.size()];
            if (cross(a, b, c) <= 1e-12) {
                continue;  // reflex or flat
            }
            bool empty = true;
            for (std::size_t m : idx) {
                if (m == a || m == b || m == c) continue;
                if (cross(a, b, m) >= 0.0 && cross(b, c, m) >= 0.0 && cross(c, a, m) >= 0.0) {
                    empty = false;
                    break;
                }
            }
            if (!empty) continue;
            out.push_back({a, b, c});
            idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(k));
            clipped = true;
            break;
        }
        if (!clipped) {
            break;
        }
    }
    for (std::size_t i = 1; i + 1 < idx.size(); ++i) {
        out.push_back({idx[0], idx[i], idx[i + 1]});
    }
    return out;
}

}  // namespace

std::size_t CityModel::reflectorTriangleCount() const {
    std::size_t n = 0;
    for (const auto& t : triangles_) {
        n += (!t.overhead && t.reflector) ? 1 : 0;
    }
    return n;
}

void CityModel::addSurface(const std::vector<Vector3d>& ring, int building, bool reflector) {
    const Vector3d n = polygonNormal(ring);
    const double len = n.norm();
    if (len < kEps) {
        return;
    }
    const bool vertical = std::abs(n.z()) / len < 0.1;
    const Vector3d normal = vertical ? Vector3d(n.x(), n.y(), 0.0).normalized() : Vector3d(n / len);
    const int face = next_face_++;
    for (const auto& tri : triangulate(ring, n)) {
        Triangle t{ring[tri[0]], ring[tri[1]], ring[tri[2]], normal, building};
        t.reflector = reflector && vertical;
        t.face = face;
        if ((t.b - t.a).cross(t.c - t.a).norm() < 1e-6) {
            continue;
        }
        triangles_.push_back(t);
    }
}

void CityModel::setOrigin(double lat_rad, double lon_rad, double height_m) {
    lat0_ = lat_rad;
    lon0_ = lon_rad;
    h0_ = height_m;
    origin_ecef_ = geodetic2ecef(lat_rad, lon_rad, height_m);
}

Vector3d CityModel::toEnu(const Vector3d& ecef) const {
    return ecef2enu(ecef - origin_ecef_, lat0_, lon0_);
}

Vector3d CityModel::toEcef(const Vector3d& enu) const {
    return origin_ecef_ + enu2ecef(enu, lat0_, lon0_);
}

CityModel CityModel::loadCityGml(const std::string& path, double origin_lat_deg,
                                 double origin_lon_deg, double origin_height_m,
                                 double geoid_height_m, double radius_m, bool lod2) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("cannot open city model: " + path);
    }
    std::stringstream buffer;
    buffer << in.rdbuf();
    const std::string text = buffer.str();

    CityModel model;
    model.setOrigin(origin_lat_deg * kPi / 180.0, origin_lon_deg * kPi / 180.0, origin_height_m);

    const std::string solid_open = "<bldg:lod1Solid>";
    const std::string solid_close = "</bldg:lod1Solid>";
    const std::string pos_open = "<gml:posList";
    const std::string pos_close = "</gml:posList>";
    // Exterior rings (posLists right after <gml:exterior>) in [from, to).
    const auto exteriorRings = [&](std::size_t from, std::size_t to) {
        std::vector<std::vector<Vector3d>> rings;
        std::size_t p = from;
        while ((p = text.find("<gml:exterior>", p)) != std::string::npos && p < to) {
            const std::size_t list = text.find(pos_open, p);
            if (list == std::string::npos || list >= to) {
                break;
            }
            const std::size_t start = text.find('>', list) + 1;
            const std::size_t stop = text.find(pos_close, start);
            std::istringstream values(text.substr(start, stop - start));
            std::vector<Vector3d> ring;
            double lat = 0.0;
            double lon = 0.0;
            double h = 0.0;
            while (values >> lat >> lon >> h) {
                const Vector3d v = model.toEnu(geodetic2ecef(lat * kPi / 180.0, lon * kPi / 180.0,
                                                             h + geoid_height_m));
                if (ring.empty() || (v - ring.back()).norm() > 1e-6) {
                    ring.push_back(v);
                }
            }
            if (ring.size() >= 2 && (ring.front() - ring.back()).norm() < 1e-6) {
                ring.pop_back();
            }
            if (ring.size() >= 3) {
                rings.push_back(std::move(ring));
            }
            p = stop;
        }
        return rings;
    };
    // Surfaces of one LOD2 kind (element `tag`) of the building in [from, to).
    const auto lod2Rings = [&](std::size_t from, std::size_t to, const std::string& tag) {
        std::vector<std::vector<Vector3d>> rings;
        const std::string open = "<bldg:" + tag;
        const std::string close = "</bldg:" + tag + ">";
        std::size_t p = from;
        while ((p = text.find(open, p)) != std::string::npos && p < to) {
            const char next = text[p + open.size()];
            const std::size_t stop = text.find(close, p);
            if (stop == std::string::npos || stop > to) {
                break;
            }
            if (next == ' ' || next == '>') {
                for (auto& r : exteriorRings(p, stop)) {
                    rings.push_back(std::move(r));
                }
            }
            p = stop + close.size();
        }
        return rings;
    };
    std::size_t at = 0;
    while ((at = text.find(solid_open, at)) != std::string::npos) {
        const std::size_t end = text.find(solid_close, at);
        if (end == std::string::npos) {
            break;
        }
        std::vector<std::vector<Vector3d>> rings;
        std::size_t p = at;
        while ((p = text.find(pos_open, p)) != std::string::npos && p < end) {
            const std::size_t start = text.find('>', p) + 1;
            const std::size_t stop = text.find(pos_close, start);
            std::istringstream values(text.substr(start, stop - start));
            std::vector<Vector3d> ring;
            double lat = 0.0;
            double lon = 0.0;
            double h = 0.0;
            while (values >> lat >> lon >> h) {
                ring.push_back(model.toEnu(geodetic2ecef(lat * kPi / 180.0, lon * kPi / 180.0,
                                                         h + geoid_height_m)));
            }
            if (ring.size() >= 2 && (ring.front() - ring.back()).norm() < 1e-6) {
                ring.pop_back();
            }
            if (ring.size() >= 3) {
                rings.push_back(std::move(ring));
            }
            p = stop;
        }
        at = end + solid_close.size();
        if (rings.empty()) {
            continue;
        }
        bool near = radius_m <= 0.0;
        double bottom = std::numeric_limits<double>::infinity();
        double top = -std::numeric_limits<double>::infinity();
        for (const auto& ring : rings) {
            for (const auto& v : ring) {
                near = near || std::hypot(v.x(), v.y()) <= radius_m;
                bottom = std::min(bottom, v.z());
                top = std::max(top, v.z());
            }
        }
        if (!near) {
            continue;
        }
        const int building = static_cast<int>(model.footprints_.size());
        Footprint fp;
        fp.bottom = bottom;
        fp.top = top;
        bool lod2_walls = false;
        if (lod2) {
            // The building's LOD2 surfaces follow its LOD1 solid.
            const std::size_t solid_end = at;
            std::size_t building_end = text.find("</bldg:Building>", solid_end);
            if (building_end == std::string::npos) {
                building_end = text.size();
            }
            const std::size_t next_solid = text.find(solid_open, solid_end);
            if (next_solid != std::string::npos) {
                building_end = std::min(building_end, next_solid);
            }
            const auto walls = lod2Rings(solid_end, building_end, "WallSurface");
            if (!walls.empty()) {
                lod2_walls = true;
                ++model.lod2_buildings_;
                for (const auto& r : walls) {
                    model.addSurface(r, building, true);
                }
                for (const auto& r : lod2Rings(solid_end, building_end, "RoofSurface")) {
                    const Vector3d n = polygonNormal(r);
                    if (n.norm() > kEps && std::abs(n.z()) / n.norm() < 0.95) {
                        model.addSurface(r, building, false);  // sloped roofs only
                    }
                }
                for (const auto& r : lod2Rings(solid_end, building_end, "BuildingInstallation")) {
                    model.addSurface(r, building, true);
                }
            }
        }
        double best_mean = std::numeric_limits<double>::infinity();
        for (const auto& ring : rings) {
            const Vector3d n = polygonNormal(ring);
            const double len = n.norm();
            if (len < kEps) {
                continue;
            }
            if (std::abs(n.z()) / len > 0.9) {
                // Horizontal: the lowest is the footprint.
                double mean = 0.0;
                for (const auto& v : ring) {
                    mean += v.z();
                }
                mean /= static_cast<double>(ring.size());
                if (mean < best_mean) {
                    best_mean = mean;
                    fp.ring = ring;
                }
            } else if (!lod2_walls && std::abs(n.z()) / len < 0.1) {
                const Vector3d unit(n.x() / len, n.y() / len, 0.0);
                const Vector3d horizontal = unit.normalized();
                const int face = model.next_face_++;
                for (std::size_t i = 1; i + 1 < ring.size(); ++i) {
                    Triangle t{ring[0], ring[i], ring[i + 1], horizontal, building};
                    t.face = face;
                    model.triangles_.push_back(t);
                }
            }
        }
        if (!fp.ring.empty()) {
            fp.min_x = fp.max_x = fp.ring[0].x();
            fp.min_y = fp.max_y = fp.ring[0].y();
            for (const auto& v : fp.ring) {
                fp.min_x = std::min(fp.min_x, v.x());
                fp.max_x = std::max(fp.max_x, v.x());
                fp.min_y = std::min(fp.min_y, v.y());
                fp.max_y = std::max(fp.max_y, v.y());
            }
        }
        model.footprints_.push_back(std::move(fp));
    }

    // Bridges and elevated roads: every surface blocks from above.
    const std::string bridge_open = "<brid:Bridge";
    const std::string bridge_close = "</brid:Bridge>";
    at = 0;
    while ((at = text.find(bridge_open, at)) != std::string::npos) {
        const std::size_t end = text.find(bridge_close, at);
        if (end == std::string::npos) {
            break;
        }
        std::vector<std::vector<Vector3d>> polygons;
        bool near = radius_m <= 0.0;
        std::size_t p = at;
        while ((p = text.find(pos_open, p)) != std::string::npos && p < end) {
            const std::size_t start = text.find('>', p) + 1;
            const std::size_t stop = text.find(pos_close, start);
            std::istringstream values(text.substr(start, stop - start));
            std::vector<Vector3d> ring;
            double lat = 0.0;
            double lon = 0.0;
            double h = 0.0;
            while (values >> lat >> lon >> h) {
                ring.push_back(model.toEnu(geodetic2ecef(lat * kPi / 180.0, lon * kPi / 180.0,
                                                         h + geoid_height_m)));
                near = near || std::hypot(ring.back().x(), ring.back().y()) <= radius_m;
            }
            if (ring.size() >= 2 && (ring.front() - ring.back()).norm() < 1e-6) {
                ring.pop_back();
            }
            if (ring.size() >= 3) {
                polygons.push_back(std::move(ring));
            }
            p = stop;
        }
        if (near) {
            for (const auto& polygon : polygons) {
                model.addOverhead(polygon);
            }
        }
        at = end + bridge_close.size();
    }
    model.finalize();
    return model;
}

void CityModel::addOverhead(const std::vector<Vector3d>& polygon_enu) {
    if (polygon_enu.size() < 3) {
        return;
    }
    const Vector3d n = polygonNormal(polygon_enu);
    if (n.norm() < kEps) {
        return;
    }
    for (std::size_t i = 1; i + 1 < polygon_enu.size(); ++i) {
        Triangle t{polygon_enu[0], polygon_enu[i], polygon_enu[i + 1], n.normalized(), -1};
        t.overhead = true;
        triangles_.push_back(t);
        ++overhead_count_;
    }
}

void CityModel::addBuilding(const std::vector<Vector3d>& footprint_enu, double bottom_up_m,
                            double top_up_m) {
    if (footprint_enu.size() < 3) {
        throw std::invalid_argument("CityModel::addBuilding: footprint needs 3+ vertices");
    }
    const int building = static_cast<int>(footprints_.size());
    Footprint fp;
    fp.bottom = bottom_up_m;
    fp.top = top_up_m;
    fp.min_x = fp.max_x = footprint_enu[0].x();
    fp.min_y = fp.max_y = footprint_enu[0].y();
    for (std::size_t i = 0; i < footprint_enu.size(); ++i) {
        const Vector3d a(footprint_enu[i].x(), footprint_enu[i].y(), bottom_up_m);
        const Vector3d& nb = footprint_enu[(i + 1) % footprint_enu.size()];
        const Vector3d b(nb.x(), nb.y(), bottom_up_m);
        const Vector3d a_top(a.x(), a.y(), top_up_m);
        const Vector3d b_top(b.x(), b.y(), top_up_m);
        const Vector3d edge = b - a;
        const Vector3d normal = Vector3d(edge.y(), -edge.x(), 0.0).normalized();
        const int face = next_face_++;
        Triangle lower{a, b, b_top, normal, building};
        Triangle upper{a, b_top, a_top, normal, building};
        lower.face = upper.face = face;
        triangles_.push_back(lower);
        triangles_.push_back(upper);
        fp.ring.push_back(a);
        fp.min_x = std::min(fp.min_x, a.x());
        fp.max_x = std::max(fp.max_x, a.x());
        fp.min_y = std::min(fp.min_y, a.y());
        fp.max_y = std::max(fp.max_y, a.y());
    }
    footprints_.push_back(std::move(fp));
}

void CityModel::buildGround() {
    ground_.clear();
    ground_nx_ = ground_ny_ = 0;
    if (footprints_.empty()) {
        return;
    }
    double x0 = std::numeric_limits<double>::infinity();
    double y0 = x0;
    double x1 = -x0;
    double y1 = -x0;
    for (const auto& fp : footprints_) {
        if (fp.ring.empty()) {
            continue;
        }
        x0 = std::min(x0, fp.min_x);
        y0 = std::min(y0, fp.min_y);
        x1 = std::max(x1, fp.max_x);
        y1 = std::max(y1, fp.max_y);
    }
    if (!std::isfinite(x0)) {
        return;
    }
    ground_x0_ = x0 - kGroundRadiusM;
    ground_y0_ = y0 - kGroundRadiusM;
    ground_nx_ = static_cast<int>(std::ceil((x1 - x0 + 2.0 * kGroundRadiusM) / kGroundCellM)) + 1;
    ground_ny_ = static_cast<int>(std::ceil((y1 - y0 + 2.0 * kGroundRadiusM) / kGroundCellM)) + 1;
    const std::size_t size = static_cast<std::size_t>(ground_nx_) * static_cast<std::size_t>(ground_ny_);
    std::vector<double> num(size, 0.0);
    std::vector<double> den(size, 0.0);
    // Each building adds its base height to the nodes around it, weighted by
    // 1 / d^2 (d the distance to its nearest footprint vertex, at least one
    // cell).
    for (const auto& fp : footprints_) {
        if (fp.ring.empty()) {
            continue;
        }
        const int ix0 = std::max(0, static_cast<int>(std::floor((fp.min_x - kGroundRadiusM - ground_x0_) / kGroundCellM)));
        const int ix1 = std::min(ground_nx_ - 1, static_cast<int>(std::ceil((fp.max_x + kGroundRadiusM - ground_x0_) / kGroundCellM)));
        const int iy0 = std::max(0, static_cast<int>(std::floor((fp.min_y - kGroundRadiusM - ground_y0_) / kGroundCellM)));
        const int iy1 = std::min(ground_ny_ - 1, static_cast<int>(std::ceil((fp.max_y + kGroundRadiusM - ground_y0_) / kGroundCellM)));
        for (int iy = iy0; iy <= iy1; ++iy) {
            const double y = ground_y0_ + iy * kGroundCellM;
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double x = ground_x0_ + ix * kGroundCellM;
                double d2 = std::numeric_limits<double>::infinity();
                for (const auto& v : fp.ring) {
                    d2 = std::min(d2, (v.x() - x) * (v.x() - x) + (v.y() - y) * (v.y() - y));
                }
                if (d2 > kGroundRadiusM * kGroundRadiusM) {
                    continue;
                }
                const double w = 1.0 / std::max(d2, kGroundCellM * kGroundCellM);
                const std::size_t k = static_cast<std::size_t>(iy) * ground_nx_ + ix;
                num[k] += w * fp.bottom;
                den[k] += w;
            }
        }
    }
    ground_.assign(size, std::numeric_limits<double>::quiet_NaN());
    for (std::size_t k = 0; k < size; ++k) {
        if (den[k] > 0.0) {
            ground_[k] = num[k] / den[k];
        }
    }
}

double CityModel::groundUp(double x, double y) const {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (ground_.empty()) {
        return nan;
    }
    const double fx = (x - ground_x0_) / kGroundCellM;
    const double fy = (y - ground_y0_) / kGroundCellM;
    const int ix = static_cast<int>(std::floor(fx));
    const int iy = static_cast<int>(std::floor(fy));
    if (ix < 0 || iy < 0 || ix + 1 >= ground_nx_ || iy + 1 >= ground_ny_) {
        return nan;
    }
    const double tx = fx - ix;
    const double ty = fy - iy;
    // Bilinear over the nodes that have data.
    double sum = 0.0;
    double wsum = 0.0;
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 2; ++i) {
            const double g = ground_[static_cast<std::size_t>(iy + j) * ground_nx_ + ix + i];
            const double w = (i ? tx : 1.0 - tx) * (j ? ty : 1.0 - ty);
            if (std::isfinite(g) && w > 0.0) {
                sum += w * g;
                wsum += w;
            }
        }
    }
    return wsum > 0.0 ? sum / wsum : nan;
}

namespace {
std::int64_t deckKey(int ix, int iy) {
    return (static_cast<std::int64_t>(ix) + (1 << 24)) * (std::int64_t(1) << 26) + (iy + (1 << 24));
}
}  // namespace

void CityModel::buildDecks() {
    decks_.clear();
    for (const auto& t : triangles_) {
        if (!t.overhead || std::abs(t.normal.z()) < 0.3) {
            continue;
        }
        // Cells whose centre lies inside the triangle (horizontally); the
        // surface height there from the triangle's plane.
        const double x0 = std::min({t.a.x(), t.b.x(), t.c.x()});
        const double x1 = std::max({t.a.x(), t.b.x(), t.c.x()});
        const double y0 = std::min({t.a.y(), t.b.y(), t.c.y()});
        const double y1 = std::max({t.a.y(), t.b.y(), t.c.y()});
        const double det = (t.b.y() - t.c.y()) * (t.a.x() - t.c.x()) +
                           (t.c.x() - t.b.x()) * (t.a.y() - t.c.y());
        if (std::abs(det) < 1e-9) {
            continue;
        }
        for (int iy = static_cast<int>(std::floor(y0 / kDeckCellM));
             iy <= static_cast<int>(std::floor(y1 / kDeckCellM)); ++iy) {
            for (int ix = static_cast<int>(std::floor(x0 / kDeckCellM));
                 ix <= static_cast<int>(std::floor(x1 / kDeckCellM)); ++ix) {
                const double x = (ix + 0.5) * kDeckCellM;
                const double y = (iy + 0.5) * kDeckCellM;
                const double l1 = ((t.b.y() - t.c.y()) * (x - t.c.x()) +
                                   (t.c.x() - t.b.x()) * (y - t.c.y())) / det;
                const double l2 = ((t.c.y() - t.a.y()) * (x - t.c.x()) +
                                   (t.a.x() - t.c.x()) * (y - t.c.y())) / det;
                const double l3 = 1.0 - l1 - l2;
                if (l1 < 0.0 || l2 < 0.0 || l3 < 0.0) {
                    continue;
                }
                decks_[deckKey(ix, iy)].push_back(l1 * t.a.z() + l2 * t.b.z() + l3 * t.c.z());
            }
        }
    }
    for (auto& [key, levels] : decks_) {
        std::sort(levels.begin(), levels.end());
        std::vector<double> merged;
        for (double z : levels) {
            if (merged.empty() || z - merged.back() > kDeckMergeM) {
                merged.push_back(z);
            } else {
                merged.back() = z;  // keep the top of a deck
            }
        }
        levels.swap(merged);
    }
}

std::vector<double> CityModel::deckLevels(double x, double y) const {
    const auto it = decks_.find(deckKey(static_cast<int>(std::floor(x / kDeckCellM)),
                                        static_cast<int>(std::floor(y / kDeckCellM))));
    return it == decks_.end() ? std::vector<double>{} : it->second;
}

void CityModel::finalize(double cell_size_m) {
    cell_ = cell_size_m;
    cells_.clear();
    wall_cells_.clear();
    footprint_cells_.clear();
    buildGround();
    buildDecks();
    if (triangles_.empty()) {
        nx_ = ny_ = 0;
        max_up_ = 0.0;
        return;
    }
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = max_x;
    min_x_ = min_y_ = std::numeric_limits<double>::infinity();
    max_up_ = -std::numeric_limits<double>::infinity();
    for (const auto& t : triangles_) {
        for (const Vector3d* v : {&t.a, &t.b, &t.c}) {
            min_x_ = std::min(min_x_, v->x());
            min_y_ = std::min(min_y_, v->y());
            max_x = std::max(max_x, v->x());
            max_y = std::max(max_y, v->y());
            max_up_ = std::max(max_up_, v->z());
        }
    }
    nx_ = std::max(1, static_cast<int>(std::ceil((max_x - min_x_) / cell_)) + 1);
    ny_ = std::max(1, static_cast<int>(std::ceil((max_y - min_y_) / cell_)) + 1);
    cells_.assign(static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_), {});
    wall_cells_.assign(cells_.size(), {});
    footprint_cells_.assign(cells_.size(), {});
    for (int b = 0; b < static_cast<int>(footprints_.size()); ++b) {
        const Footprint& fp = footprints_[static_cast<std::size_t>(b)];
        if (fp.ring.size() < 3) {
            continue;
        }
        const int ix0 = std::clamp(static_cast<int>((fp.min_x - min_x_) / cell_), 0, nx_ - 1);
        const int ix1 = std::clamp(static_cast<int>((fp.max_x - min_x_) / cell_), 0, nx_ - 1);
        const int iy0 = std::clamp(static_cast<int>((fp.min_y - min_y_) / cell_), 0, ny_ - 1);
        const int iy1 = std::clamp(static_cast<int>((fp.max_y - min_y_) / cell_), 0, ny_ - 1);
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                footprint_cells_[static_cast<std::size_t>(cellIndex(ix, iy))].push_back(b);
            }
        }
    }
    for (auto& t : triangles_) {
        t.z_max = std::max({t.a.z(), t.b.z(), t.c.z()});
    }
    for (int i = 0; i < static_cast<int>(triangles_.size()); ++i) {
        const auto& t = triangles_[static_cast<std::size_t>(i)];
        const double x0 = std::min({t.a.x(), t.b.x(), t.c.x()});
        const double x1 = std::max({t.a.x(), t.b.x(), t.c.x()});
        const double y0 = std::min({t.a.y(), t.b.y(), t.c.y()});
        const double y1 = std::max({t.a.y(), t.b.y(), t.c.y()});
        const int ix0 = std::clamp(static_cast<int>((x0 - min_x_) / cell_), 0, nx_ - 1);
        const int ix1 = std::clamp(static_cast<int>((x1 - min_x_) / cell_), 0, nx_ - 1);
        const int iy0 = std::clamp(static_cast<int>((y0 - min_y_) / cell_), 0, ny_ - 1);
        const int iy1 = std::clamp(static_cast<int>((y1 - min_y_) / cell_), 0, ny_ - 1);
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                cells_[static_cast<std::size_t>(cellIndex(ix, iy))].push_back(i);
                if (!t.overhead && t.reflector) {
                    wall_cells_[static_cast<std::size_t>(cellIndex(ix, iy))].push_back(i);
                }
            }
        }
    }
    buildFaces();
}

bool CityModel::rayHitsTriangle(const Triangle& t, const Vector3d& p, const Vector3d& d,
                                double max_t, double* hit_t) const {
    // Moller-Trumbore.
    const Vector3d e1 = t.b - t.a;
    const Vector3d e2 = t.c - t.a;
    const Vector3d h = d.cross(e2);
    const double det = e1.dot(h);
    if (std::abs(det) < 1e-12) {
        return false;
    }
    const double inv = 1.0 / det;
    const Vector3d s = p - t.a;
    const double u = inv * s.dot(h);
    if (u < 0.0 || u > 1.0) {
        return false;
    }
    const Vector3d q = s.cross(e1);
    const double v = inv * d.dot(q);
    if (v < 0.0 || u + v > 1.0) {
        return false;
    }
    const double dist = inv * e2.dot(q);
    if (hit_t) {
        *hit_t = dist;
    }
    return dist > 1e-4 && dist < max_t;
}

template <typename Fn>
void CityModel::forCellsAlong(double x0, double y0, double dx, double dy, double length,
                              Fn&& fn) const {
    if (nx_ == 0) {
        return;
    }
    // Clip the horizontal segment to the grid box (Amanatides-Woo traversal).
    const double gx1 = min_x_ + nx_ * cell_;
    const double gy1 = min_y_ + ny_ * cell_;
    double t0 = 0.0;
    double t1 = length;
    const auto clip = [&](double origin, double dir, double lo, double hi) {
        if (std::abs(dir) < 1e-12) {
            return origin >= lo && origin <= hi;
        }
        double a = (lo - origin) / dir;
        double b = (hi - origin) / dir;
        if (a > b) {
            std::swap(a, b);
        }
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
        return t0 <= t1;
    };
    if (!clip(x0, dx, min_x_, gx1) || !clip(y0, dy, min_y_, gy1)) {
        return;
    }
    const double sx = x0 + dx * t0;
    const double sy = y0 + dy * t0;
    int ix = std::clamp(static_cast<int>((sx - min_x_) / cell_), 0, nx_ - 1);
    int iy = std::clamp(static_cast<int>((sy - min_y_) / cell_), 0, ny_ - 1);
    const int step_x = dx > 0 ? 1 : -1;
    const int step_y = dy > 0 ? 1 : -1;
    const double inf = std::numeric_limits<double>::infinity();
    const double delta_x = std::abs(dx) > 1e-12 ? cell_ / std::abs(dx) : inf;
    const double delta_y = std::abs(dy) > 1e-12 ? cell_ / std::abs(dy) : inf;
    double next_x = std::abs(dx) > 1e-12
                        ? t0 + ((min_x_ + (ix + (dx > 0 ? 1 : 0)) * cell_) - sx) / dx
                        : inf;
    double next_y = std::abs(dy) > 1e-12
                        ? t0 + ((min_y_ + (iy + (dy > 0 ? 1 : 0)) * cell_) - sy) / dy
                        : inf;
    double enter = t0;  // horizontal distance at which the segment enters the cell
    while (true) {
        if (!fn(cellIndex(ix, iy), enter)) {
            return;
        }
        enter = std::min(next_x, next_y);
        if (next_x < next_y) {
            if (next_x > t1) {
                return;
            }
            ix += step_x;
            next_x += delta_x;
        } else {
            if (next_y > t1) {
                return;
            }
            iy += step_y;
            next_y += delta_y;
        }
        if (ix < 0 || iy < 0 || ix >= nx_ || iy >= ny_) {
            return;
        }
    }
}

bool CityModel::segmentClear(const Vector3d& p, const Vector3d& d, double max_t, int skip) const {
    if (nx_ == 0) {
        return true;
    }
    const double horizontal = std::hypot(d.x(), d.y());
    double length = max_t * horizontal;
    if (d.z() > 0.0) {
        if (p.z() >= max_up_) {
            return true;
        }
        length = std::min(length, (max_up_ - p.z()) / d.z() * horizontal);
    }
    if (horizontal < 1e-9) {
        length = 0.0;
    }
    bool clear = true;
    const double hx = horizontal > 1e-9 ? d.x() / horizontal : 0.0;
    const double hy = horizontal > 1e-9 ? d.y() / horizontal : 0.0;
    // Height the ray has reached per metre of horizontal travel: a rising
    // ray cannot hit a triangle that ends below where it enters the cell.
    const double rise = horizontal > 1e-9 ? d.z() / horizontal : 0.0;
    forCellsAlong(p.x(), p.y(), hx, hy, length + cell_ * 1e-3, [&](int cell, double enter) {
        const double ray_z = rise > 0.0 ? p.z() + rise * std::max(enter, 0.0)
                                        : -std::numeric_limits<double>::infinity();
        for (int idx : cells_[static_cast<std::size_t>(cell)]) {
            if (idx == skip) {
                continue;
            }
            const Triangle& t = triangles_[static_cast<std::size_t>(idx)];
            if (t.z_max < ray_z - 1e-6 ||
                (t.overhead && rise > 0.0 && t.z_max < p.z() + kOverheadClearanceM)) {
                continue;
            }
            double hit = 0.0;
            if (rayHitsTriangle(t, p, d, max_t, &hit) &&
                (!t.overhead || hit * d.z() > kOverheadClearanceM)) {
                clear = false;
                return false;
            }
        }
        return true;
    });
    return clear;
}

bool CityModel::lineOfSight(const Vector3d& p_enu, const Vector3d& dir_enu) const {
    if (dir_enu.z() <= 0.0) {
        return false;
    }
    return segmentClear(p_enu, dir_enu, std::numeric_limits<double>::infinity(), -1);
}

bool CityModel::indoor(const Vector3d& p) const {
    // Footprints lie inside the wall grid: look only at the point's cell.
    if (footprint_cells_.empty()) {
        return false;
    }
    const int ix = static_cast<int>(std::floor((p.x() - min_x_) / cell_));
    const int iy = static_cast<int>(std::floor((p.y() - min_y_) / cell_));
    if (ix < 0 || iy < 0 || ix >= nx_ || iy >= ny_) {
        return false;
    }
    for (int id : footprint_cells_[static_cast<std::size_t>(cellIndex(ix, iy))]) {
        const Footprint& fp = footprints_[static_cast<std::size_t>(id)];
        if (fp.ring.size() < 3 || p.x() < fp.min_x || p.x() > fp.max_x || p.y() < fp.min_y ||
            p.y() > fp.max_y || p.z() > fp.top) {
            continue;
        }
        bool inside = false;
        for (std::size_t i = 0, j = fp.ring.size() - 1; i < fp.ring.size(); j = i++) {
            const Vector3d& a = fp.ring[i];
            const Vector3d& b = fp.ring[j];
            if ((a.y() > p.y()) != (b.y() > p.y()) &&
                p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
                inside = !inside;
            }
        }
        if (inside) {
            return true;
        }
    }
    return false;
}

std::vector<int> CityModel::wallsWithin(const Vector3d& p, double max_distance_m) const {
    const int r = static_cast<int>(std::ceil(max_distance_m / cell_));
    const int cx = static_cast<int>(std::floor((p.x() - min_x_) / cell_));
    const int cy = static_cast<int>(std::floor((p.y() - min_y_) / cell_));
    // A triangle spans several cells: keep its first sighting (per-thread
    // stamps instead of sorting what can be 10^5 entries in LOD2), then
    // restore ascending order, which the callers' tie-breaks rely on.
    thread_local std::vector<std::uint32_t> stamp;
    thread_local std::uint32_t epoch = 0;
    if (stamp.size() < triangles_.size()) {
        stamp.assign(triangles_.size(), 0);
        epoch = 0;
    }
    if (++epoch == 0) {
        std::fill(stamp.begin(), stamp.end(), 0);
        epoch = 1;
    }
    std::vector<int> candidates;
    for (int iy = std::max(0, cy - r); iy <= std::min(ny_ - 1, cy + r); ++iy) {
        for (int ix = std::max(0, cx - r); ix <= std::min(nx_ - 1, cx + r); ++ix) {
            for (int idx : wall_cells_[static_cast<std::size_t>(cellIndex(ix, iy))]) {
                std::uint32_t& seen = stamp[static_cast<std::size_t>(idx)];
                if (seen != epoch) {
                    seen = epoch;
                    candidates.push_back(idx);
                }
            }
        }
    }
    std::sort(candidates.begin(), candidates.end());
    return candidates;
}

void CityModel::buildFaces() {
    faces_.clear();
    face_of_triangle_.assign(triangles_.size(), -1);
    // One face per source polygon and plane: a LOD2 polygon that is not
    // quite planar keeps its triangles' own planes (offset to 1 um).
    std::map<std::pair<int, long long>, int> by_id;
    for (int i = 0; i < static_cast<int>(triangles_.size()); ++i) {
        const Triangle& t = triangles_[static_cast<std::size_t>(i)];
        if (t.overhead || !t.reflector) {
            continue;
        }
        int f = -1;
        if (t.face >= 0) {
            const std::pair<int, long long> key{t.face, std::llround(t.a.dot(t.normal) * 1e6)};
            const auto it = by_id.find(key);
            if (it != by_id.end()) {
                f = it->second;
            } else {
                f = static_cast<int>(faces_.size());
                by_id[key] = f;
            }
        } else {
            f = static_cast<int>(faces_.size());
        }
        if (f == static_cast<int>(faces_.size())) {
            Face face;
            face.a = t.a;
            face.normal = t.normal;
            faces_.push_back(face);
        }
        Face& face = faces_[static_cast<std::size_t>(f)];
        face.tris.push_back(i);
        face.verts.insert(face.verts.end(), {t.a, t.b, t.c});
        face_of_triangle_[static_cast<std::size_t>(i)] = f;
    }
    for (Face& f : faces_) {
        // Horizontal extent: the extreme vertices along the wall.
        const Eigen::Vector2d along(-f.normal.y(), f.normal.x());
        double lo = std::numeric_limits<double>::infinity();
        double hi = -lo;
        f.min_x = f.min_y = std::numeric_limits<double>::infinity();
        f.max_x = f.max_y = -std::numeric_limits<double>::infinity();
        for (const Vector3d& v : f.verts) {
            const double s = along.dot(v.head<2>());
            if (s < lo) {
                lo = s;
                f.e0 = v.head<2>();
            }
            if (s > hi) {
                hi = s;
                f.e1 = v.head<2>();
            }
            f.min_x = std::min(f.min_x, v.x());
            f.max_x = std::max(f.max_x, v.x());
            f.min_y = std::min(f.min_y, v.y());
            f.max_y = std::max(f.max_y, v.y());
        }
    }
}

int CityModel::insideFace(const Face& f, const Vector3d& point) const {
    for (int idx : f.tris) {
        if (insideTriangle(triangles_[static_cast<std::size_t>(idx)], point)) {
            return idx;
        }
    }
    return -1;
}

bool CityModel::insideTriangle(const Triangle& t, const Vector3d& point) {
    const Vector3d v0 = t.c - t.a;
    const Vector3d v1 = t.b - t.a;
    const Vector3d v2 = point - t.a;
    const double d00 = v0.dot(v0), d01 = v0.dot(v1), d11 = v1.dot(v1);
    const double d20 = v2.dot(v0), d21 = v2.dot(v1);
    const double denom = d00 * d11 - d01 * d01;
    if (std::abs(denom) < 1e-12) {
        return false;
    }
    const double a = (d11 * d20 - d01 * d21) / denom;
    const double b = (d00 * d21 - d01 * d20) / denom;
    return !(a < 0.0 || b < 0.0 || a + b > 1.0);
}

CityPaths CityModel::paths(const Vector3d& p, double azimuth, double elevation,
                           int max_reflections, double max_distance_m,
                           bool reflections_when_los, int max_bounces,
                           double multi_bounce_distance_m) const {
    CityPaths out;
    const Vector3d u(std::sin(azimuth) * std::cos(elevation), std::cos(azimuth) * std::cos(elevation),
                     std::sin(elevation));
    out.los = lineOfSight(p, u);
    if (max_reflections <= 0 || nx_ == 0 || (out.los && !reflections_when_los)) {
        return out;
    }
    // Walls within max_distance_m horizontally.
    const std::vector<int> candidates = wallsWithin(p, max_distance_m);

    for (int idx : candidates) {
        const Triangle& t = triangles_[static_cast<std::size_t>(idx)];
        Vector3d n = t.normal;
        double d = (p - t.a).dot(n);
        if (d < 0.0) {
            n = -n;
            d = -d;
        }
        const double un = u.dot(n);
        if (d < 1e-3 || un <= 1e-6 || d > max_distance_m) {
            continue;  // satellite behind the wall
        }
        // Image of the antenna behind the wall; the reflected ray leaves the
        // wall at P towards the satellite.
        const Vector3d image = p - 2.0 * d * n;
        const Vector3d point = image + (d / un) * u;
        if (!insideTriangle(t, point)) {
            continue;
        }
        const Vector3d to_point = point - p;
        const double leg = to_point.norm();
        if (!segmentClear(p, to_point / leg, leg - 1e-3, idx) ||
            !segmentClear(point + 1e-3 * n, u, std::numeric_limits<double>::infinity(), idx)) {
            continue;
        }
        const double excess = 2.0 * d * un;
        bool duplicate = false;
        for (const auto& e : out.reflections) {
            duplicate = duplicate || std::abs(e.excess_m - excess) < 1e-3;
        }
        if (!duplicate) {
            out.reflections.push_back({excess, point});
        }
    }
    if (max_bounces > 1) {
        multiBounce(p, u, max_bounces, std::min(max_distance_m, multi_bounce_distance_m),
                    out.reflections);
    }
    std::sort(out.reflections.begin(), out.reflections.end(),
              [](const CityReflection& x, const CityReflection& y) { return x.excess_m < y.excess_m; });
    if (static_cast<int>(out.reflections.size()) > max_reflections) {
        out.reflections.resize(static_cast<std::size_t>(max_reflections));
    }
    return out;
}

void CityModel::multiBounce(const Vector3d& p, const Vector3d& u, int max_bounces,
                            double max_distance_m, std::vector<CityReflection>& out) const {
    // Image method. The chain W1..Wk runs from the antenna to the sky: the
    // antenna's image in W1 is I1, I1's image in W2 is I2, and so on. The
    // satellite's plane wave meets Wk at Qk = Ik + s u; from there the path
    // runs straight towards I(k-1) in the unfolded space, crossing W(k-1) at
    // Q(k-1), ..., W1 at Q1, then to the antenna. Every wall is oriented
    // towards the previous one (W1 towards the antenna), and a path is
    // valid when each Q lies in its triangle, both neighbours of each wall
    // are on its front side, and every leg is clear. Excess = (p - Ik) . u.
    const std::vector<int> walls = wallsWithin(p, max_distance_m);
    const std::size_t n_walls = walls.size();
    if (n_walls < 2) {
        return;
    }
    // Candidate walls: whole polygons (faces), not their triangles; a
    // facade split into many triangles is still one reflector.
    struct Wall {
        const Face* f;
        Eigen::Vector2d e0, e1;
    };
    std::vector<Wall> w;
    {
        std::vector<int> ids;
        ids.reserve(n_walls);
        for (int idx : walls) {
            const int f = face_of_triangle_[static_cast<std::size_t>(idx)];
            if (f >= 0) ids.push_back(f);
        }
        std::sort(ids.begin(), ids.end());
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        w.reserve(ids.size());
        for (int f : ids) {
            const Face& face = faces_[static_cast<std::size_t>(f)];
            const double dx = std::max({face.min_x - p.x(), 0.0, p.x() - face.max_x});
            const double dy = std::max({face.min_y - p.y(), 0.0, p.y() - face.max_y});
            if (std::hypot(dx, dy) <= max_distance_m && (face.e1 - face.e0).squaredNorm() > 1e-6) {
                w.push_back({&face, face.e0, face.e1});
            }
        }
    }
    if (w.size() < 2) {
        return;
    }
    const auto front = [](const Face& f, const Vector3d& n, const Face& other) {
        double best = -std::numeric_limits<double>::infinity();
        for (const Vector3d& v : other.verts) {
            best = std::max(best, (v - f.a).dot(n));
        }
        return best;
    };
    // Horizontal beam: the paths through W_j leave the apex (I_j seen from
    // above) through the window [win0, win1], the part of W_j they can use.
    // Walls are vertical, so this 2D wedge is exact: the next wall must cut
    // it beyond the window, and its cut part is the next window.
    struct Link {
        std::size_t wall;
        Vector3d n;      // oriented towards the previous wall / the antenna
        Vector3d image;  // I_j
        Eigen::Vector2d win0, win1;
    };
    const auto cross2 = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        return a.x() * b.y() - a.y() * b.x();
    };
    // Clip segment [e0, e1] to the wedge from `apex` through [w0, w1],
    // beyond the window. False when nothing is left.
    const auto clip = [&](const Eigen::Vector2d& apex, const Eigen::Vector2d& w0, const Eigen::Vector2d& w1,
                          Eigen::Vector2d& e0, Eigen::Vector2d& e1) {
        const double orient = cross2(w0 - apex, w1 - apex);
        if (std::abs(orient) < 1e-9) {
            return false;
        }
        double t0 = 0.0, t1 = 1.0;
        const Eigen::Vector2d d = e1 - e0;
        // Half-planes f(x) = c . x + k >= 0.
        const auto half = [&](const Eigen::Vector2d& from, const Eigen::Vector2d& to, double sign) {
            // Points x with sign * cross(to - from, x - from) >= 0.
            const Eigen::Vector2d edge = to - from;
            const double f0 = sign * cross2(edge, e0 - from);
            const double fd = sign * cross2(edge, d);
            if (std::abs(fd) < 1e-12) {
                return f0 >= -1e-9;
            }
            const double t = -f0 / fd;
            if (fd > 0.0) {
                t0 = std::max(t0, t);
            } else {
                t1 = std::min(t1, t);
            }
            return t0 < t1;
        };
        const double sg = orient > 0.0 ? 1.0 : -1.0;
        // Inside the wedge: left of apex->w0 and right of apex->w1 (for
        // orient > 0); beyond the window: on the far side from the apex.
        if (!half(apex, w0, sg) || !half(w1, apex, sg) || !half(w1, w0, sg)) {
            return false;
        }
        if ((t1 - t0) * d.norm() < 1e-6) {
            return false;
        }
        const Eigen::Vector2d c0 = e0 + t0 * d;
        const Eigen::Vector2d c1 = e0 + t1 * d;
        e0 = c0;
        e1 = c1;
        return true;
    };
    // 2D bounding-volume tree over the candidate walls (their horizontal
    // segments), so that extending a chain visits only the walls whose box
    // can meet the beam instead of all of them (LOD2: ~1000 walls in 60 m).
    struct Node {
        Eigen::Vector2d lo, hi;
        int left = -1, right = -1;  // children, or -1 for a leaf
        int begin = 0, end = 0;     // leaf: order[begin, end)
    };
    std::vector<int> order(w.size());
    for (std::size_t i = 0; i < w.size(); ++i) order[i] = static_cast<int>(i);
    std::vector<Node> nodes;
    nodes.reserve(2 * w.size() / 4 + 8);
    const std::function<int(int, int)> build = [&](int begin, int end) -> int {
        Node node;
        node.lo = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
        node.hi = -node.lo;
        for (int k = begin; k < end; ++k) {
            const Wall& x = w[static_cast<std::size_t>(order[static_cast<std::size_t>(k)])];
            node.lo = node.lo.cwiseMin(x.e0).cwiseMin(x.e1);
            node.hi = node.hi.cwiseMax(x.e0).cwiseMax(x.e1);
        }
        const int id = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (end - begin <= 4) {
            nodes[static_cast<std::size_t>(id)].begin = begin;
            nodes[static_cast<std::size_t>(id)].end = end;
            return id;
        }
        const int axis = (node.hi.x() - node.lo.x()) >= (node.hi.y() - node.lo.y()) ? 0 : 1;
        const int mid = (begin + end) / 2;
        std::nth_element(order.begin() + begin, order.begin() + mid, order.begin() + end, [&](int a, int b) {
            const Wall& wa = w[static_cast<std::size_t>(a)];
            const Wall& wb = w[static_cast<std::size_t>(b)];
            return wa.e0(axis) + wa.e1(axis) < wb.e0(axis) + wb.e1(axis);
        });
        const int left = build(begin, mid);
        const int right = build(mid, end);
        nodes[static_cast<std::size_t>(id)].left = left;
        nodes[static_cast<std::size_t>(id)].right = right;
        return id;
    };
    build(0, static_cast<int>(w.size()));
    // Walls whose box is not wholly outside one of the beam's half-planes
    // (the same ones clip() uses, with slack), in ascending index order.
    const auto query = [&](const Eigen::Vector2d& apex, const Eigen::Vector2d& w0, const Eigen::Vector2d& w1,
                           std::vector<int>& found) {
        found.clear();
        const double orient = cross2(w0 - apex, w1 - apex);
        if (std::abs(orient) < 1e-9) {
            return;
        }
        const double sg = orient > 0.0 ? 1.0 : -1.0;
        const Eigen::Vector2d edges[3][2] = {{apex, w0}, {w1, apex}, {w1, w0}};
        std::vector<int> stack{0};
        while (!stack.empty()) {
            const Node& node = nodes[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            bool outside = false;
            for (const auto& e : edges) {
                const Eigen::Vector2d edge = e[1] - e[0];
                const double c[4] = {cross2(edge, Eigen::Vector2d(node.lo.x(), node.lo.y()) - e[0]),
                                     cross2(edge, Eigen::Vector2d(node.hi.x(), node.lo.y()) - e[0]),
                                     cross2(edge, Eigen::Vector2d(node.lo.x(), node.hi.y()) - e[0]),
                                     cross2(edge, Eigen::Vector2d(node.hi.x(), node.hi.y()) - e[0])};
                // max over the corners of sg * cross < 0: all outside.
                if (sg > 0.0 ? std::max({c[0], c[1], c[2], c[3]}) < -1e-6
                             : std::min({c[0], c[1], c[2], c[3]}) > 1e-6) {
                    outside = true;
                    break;
                }
            }
            if (outside) {
                continue;
            }
            if (node.left < 0) {
                for (int k = node.begin; k < node.end; ++k) found.push_back(order[static_cast<std::size_t>(k)]);
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
        std::sort(found.begin(), found.end());
    };

    std::vector<Link> chain;
    chain.reserve(static_cast<std::size_t>(max_bounces));
    std::vector<std::vector<int>> found_at(static_cast<std::size_t>(max_bounces) + 1);

    const auto finish = [&]() {
        const std::size_t k = chain.size();
        const Link& last = chain.back();
        const Face& tk = *w[last.wall].f;
        const double un = u.dot(last.n);
        if (un <= 1e-6) {
            return;
        }
        const double s = (tk.a - last.image).dot(last.n) / un;
        if (s <= 1e-6) {
            return;
        }
        {
            // The sky ray from the apex must pass through the last window.
            const Eigen::Vector2d hit = (last.image + s * u).head<2>();
            const Eigen::Vector2d a = last.win0;
            const Eigen::Vector2d b = last.win1;
            const Eigen::Vector2d ab = b - a;
            const double f = (hit - a).dot(ab) / ab.squaredNorm();
            if (f < -1e-9 || f > 1.0 + 1e-9) {
                return;
            }
        }
        std::vector<Vector3d> q(k + 1);  // q[j] = Q_j, q[0] = antenna
        std::vector<int> hit(k + 1, -1);  // triangle of each Q
        q[0] = p;
        q[k] = last.image + s * u;
        hit[k] = insideFace(tk, q[k]);
        if (hit[k] < 0) {
            return;
        }
        for (std::size_t j = k - 1; j >= 1; --j) {
            const Link& l = chain[j - 1];
            const Vector3d dir = l.image - q[j + 1];
            const double den = dir.dot(l.n);
            if (std::abs(den) < 1e-12) {
                return;
            }
            const double t = (w[l.wall].f->a - q[j + 1]).dot(l.n) / den;
            if (t <= 1e-6 || t >= 1.0) {
                return;
            }
            q[j] = q[j + 1] + t * dir;
            hit[j] = insideFace(*w[l.wall].f, q[j]);
            if (hit[j] < 0) {
                return;
            }
        }
        // Both neighbours of every wall on its front side.
        for (std::size_t j = 1; j <= k; ++j) {
            const Link& l = chain[j - 1];
            const Vector3d& a = w[l.wall].f->a;
            if ((q[j - 1] - a).dot(l.n) <= 1e-3) {
                return;
            }
            if (j < k && (q[j + 1] - a).dot(l.n) <= 1e-3) {
                return;
            }
        }
        // Legs clear: antenna -> Q1, Q_j -> Q_j+1, Q_k -> sky.
        for (std::size_t j = 0; j < k; ++j) {
            const Vector3d from = j == 0 ? q[0] : Vector3d(q[j] + 1e-3 * chain[j - 1].n);
            const Vector3d to = q[j + 1] + 1e-3 * chain[j].n;
            const Vector3d d = to - from;
            const double len = d.norm();
            if (len < 1e-6 || !segmentClear(from, d / len, len, hit[j + 1])) {
                return;
            }
        }
        if (!segmentClear(q[k] + 1e-3 * last.n, u, std::numeric_limits<double>::infinity(), hit[k])) {
            return;
        }
        const double excess = (p - last.image).dot(u);
        for (const auto& e : out) {
            if (std::abs(e.excess_m - excess) < 1e-3) {
                return;
            }
        }
        out.push_back({excess, q[1], static_cast<int>(k)});
    };

    const std::function<void()> extend = [&]() {
        const Link& prev = chain.back();
        const Face& tp = *w[prev.wall].f;
        std::vector<int>& found = found_at[chain.size()];
        query(prev.image.head<2>(), prev.win0, prev.win1, found);
        for (int fi : found) {
            const std::size_t i = static_cast<std::size_t>(fi);
            if (i == prev.wall) {
                continue;
            }
            // The 2D beam first: it is cheap and rejects most walls.
            Eigen::Vector2d e0 = w[i].e0;
            Eigen::Vector2d e1 = w[i].e1;
            if (!clip(prev.image.head<2>(), prev.win0, prev.win1, e0, e1)) {
                continue;
            }
            const Face& t = *w[i].f;
            Vector3d n = t.normal;
            // Orient towards the previous wall; it must face this one too.
            double ahead = front(t, n, tp);
            if (ahead <= 1e-3) {
                n = -n;
                ahead = front(t, n, tp);
                if (ahead <= 1e-3) {
                    continue;  // coplanar
                }
            }
            if (front(tp, prev.n, t) <= 1e-3) {
                continue;
            }
            const double d = (prev.image - t.a).dot(n);
            chain.push_back({i, n, prev.image - 2.0 * d * n, e0, e1});
            finish();
            if (static_cast<int>(chain.size()) < max_bounces) {
                extend();
            }
            chain.pop_back();
        }
    };

    for (std::size_t i = 0; i < w.size(); ++i) {
        const Face& t = *w[i].f;
        Vector3d n = t.normal;
        double d = (p - t.a).dot(n);
        if (d < 0.0) {
            n = -n;
            d = -d;
        }
        if (d < 1e-3) {
            continue;
        }
        chain.clear();
        chain.push_back({i, n, p - 2.0 * d * n, w[i].e0, w[i].e1});
        extend();
    }
}

std::vector<double> CityModel::skyline(const Vector3d& p, int bins, double max_distance_m) const {
    if (bins < 1) {
        throw std::invalid_argument("CityModel::skyline: bins must be positive");
    }
    std::vector<double> out(static_cast<std::size_t>(bins), 0.0);
    const double width = 2.0 * kPi / bins;
    // Raise the skyline of bin `k` to the elevation of a wall `t` metres away.
    const auto raise = [&](int k, double rise, double t) {
        k = ((k % bins) + bins) % bins;
        const double el = std::atan2(rise, std::max(t, 0.1));
        double& v = out[static_cast<std::size_t>(k)];
        v = std::max(v, el);
    };
    for (const Footprint& fp : footprints_) {
        const double rise = fp.top - p.z();
        if (rise <= 0.0 || fp.ring.size() < 2) {
            continue;
        }
        const double dx = std::max({fp.min_x - p.x(), 0.0, p.x() - fp.max_x});
        const double dy = std::max({fp.min_y - p.y(), 0.0, p.y() - fp.max_y});
        if (std::hypot(dx, dy) > max_distance_m) {
            continue;
        }
        for (std::size_t i = 0; i < fp.ring.size(); ++i) {
            const Vector3d& a3 = fp.ring[i];
            const Vector3d& b3 = fp.ring[(i + 1) % fp.ring.size()];
            const double ax = a3.x() - p.x();
            const double ay = a3.y() - p.y();
            const double bx = b3.x() - p.x();
            const double by = b3.y() - p.y();
            const double ex = bx - ax;
            const double ey = by - ay;
            // Azimuths (clockwise from north) of the edge ends, the sweep
            // from a to b along the shorter arc.
            const double az_a = std::atan2(ax, ay);
            double sweep = std::atan2(bx, by) - az_a;
            sweep = std::remainder(sweep, 2.0 * kPi);
            const double lo = sweep >= 0.0 ? az_a : az_a + sweep;
            const double hi = sweep >= 0.0 ? az_a + sweep : az_a;
            const int k0 = static_cast<int>(std::ceil(lo / width - kEps));
            const int k1 = static_cast<int>(std::floor(hi / width + kEps));
            bool hit = false;
            for (int k = k0; k <= k1; ++k) {
                // Ray along bin k's azimuth against the edge.
                const double az = k * width;
                const double dxr = std::sin(az);
                const double dyr = std::cos(az);
                const double den = dxr * ey - dyr * ex;
                if (std::abs(den) < 1e-12) {
                    continue;
                }
                const double t = (ax * ey - ay * ex) / den;
                if (t > 0.0 && t <= max_distance_m) {
                    raise(k, rise, t);
                    hit = true;
                }
            }
            if (!hit) {
                // An edge narrower than a bin: its nearest point, in the bin
                // of its middle.
                const double len2 = ex * ex + ey * ey;
                const double u = len2 > 0.0 ? std::clamp(-(ax * ex + ay * ey) / len2, 0.0, 1.0) : 0.0;
                const double t = std::hypot(ax + u * ex, ay + u * ey);
                if (t <= max_distance_m) {
                    raise(static_cast<int>(std::lround((az_a + 0.5 * sweep) / width)), rise, t);
                }
            }
        }
    }
    return out;
}

}  // namespace models
}  // namespace libgnss
