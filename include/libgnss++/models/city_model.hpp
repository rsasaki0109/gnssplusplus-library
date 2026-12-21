#pragma once

#include <libgnss++/core/types.hpp>

#include <string>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace libgnss {
namespace models {

/// A specular reflection of one satellite's signal off a building wall.
struct CityReflection {
    double excess_m = 0.0;            ///< extra path length over the direct ray
    Vector3d point_enu = Vector3d::Zero();  ///< last wall point before the antenna
    int bounces = 1;                  ///< walls on the path
};

/// What reaches an antenna from one satellite through a city model.
struct CityPaths {
    bool los = true;
    std::vector<CityReflection> reflections;  ///< sorted by excess, shortest first
};

/// Building walls of a 3D city model as triangles in a local East-North-Up
/// frame, for GNSS line-of-sight and single-bounce reflection tests.
///
/// Only vertical walls are kept: an antenna at street level can only lose a
/// satellite through a wall (a ray that enters a closed building from
/// outside and below its roof crosses a wall first), and only walls give
/// the specular reflections that make NLOS pseudoranges. Footprints are kept
/// for an indoor test. A uniform 2D grid over the walls makes a ray test
/// visit only the cells along its horizontal track.
class CityModel {
public:
    CityModel() = default;

    /// LOD1 solids (`bldg:lod1Solid` posLists) of a PLATEAU / CityGML file in
    /// EPSG:6697 (latitude, longitude, height above mean sea level), and the
    /// surfaces of its bridges (every posList of a `brid:Bridge`, as
    /// addOverhead()). Heights
    /// become ellipsoidal by adding `geoid_height_m` (about 36.7 m around
    /// Tokyo). The ENU origin is `origin_lat_deg`, `origin_lon_deg`,
    /// `origin_height_m` (ellipsoidal). Buildings with no vertex within
    /// `radius_m` of the origin are skipped (<= 0: keep all).
    ///
    /// With `lod2`, a building that also has LOD2 WallSurface polygons is
    /// traced against those instead of its LOD1 walls: the vertical LOD2
    /// walls and the vertical faces of its outer installations (balconies,
    /// signs) reflect; sloped roofs, non-vertical wall parts and the other
    /// installation faces only block. Flat roofs are left out (a ray from the
    /// street meets a wall first). The footprint (indoor(), groundUp(),
    /// skyline()) still comes from the LOD1 solid.
    static CityModel loadCityGml(const std::string& path, double origin_lat_deg,
                                 double origin_lon_deg, double origin_height_m,
                                 double geoid_height_m, double radius_m = 0.0,
                                 bool lod2 = false);

    /// Add a vertical-walled building from its footprint (ENU, counter- or
    /// clockwise, not closed) between two heights. For tests and synthetic
    /// scenes.
    void addBuilding(const std::vector<Vector3d>& footprint_enu, double bottom_up_m,
                     double top_up_m);

    /// Add an overhead structure's surface (a bridge or elevated road, ENU
    /// polygon, any orientation). It blocks a ray only where the ray is more
    /// than `kOverheadClearanceM` above where it started, so an antenna on a
    /// deck still sees the sky, and it reflects nothing.
    void addOverhead(const std::vector<Vector3d>& polygon_enu);
    static constexpr double kOverheadClearanceM = 1.0;
    std::size_t overheadTriangleCount() const { return overhead_count_; }

    /// Heights (ENU up, ascending) of the overhead structures' near-horizontal
    /// surfaces above a horizontal point: the decks a vehicle could be
    /// driving on there. Surfaces within `kDeckMergeM` of each other count
    /// once (a deck's top and bottom). Empty where there is no structure.
    std::vector<double> deckLevels(double x, double y) const;
    static constexpr double kDeckCellM = 2.0;
    static constexpr double kDeckMergeM = 2.5;

    /// Finish construction (builds the grid). Called by loadCityGml().
    void finalize(double cell_size_m = 10.0);

    std::size_t wallTriangleCount() const { return triangles_.size() - overhead_count_; }
    /// Wall triangles that reflect (LOD1 walls, LOD2 vertical walls).
    std::size_t reflectorTriangleCount() const;
    /// Buildings traced against LOD2 surfaces (loadCityGml with `lod2`).
    std::size_t lod2BuildingCount() const { return lod2_buildings_; }
    std::size_t buildingCount() const { return footprints_.size(); }
    const Vector3d& originEcef() const { return origin_ecef_; }
    double originLat() const { return lat0_; }
    double originLon() const { return lon0_; }
    void setOrigin(double lat_rad, double lon_rad, double height_m);

    Vector3d toEnu(const Vector3d& ecef) const;
    Vector3d toEcef(const Vector3d& enu) const;

    /// True when no wall crosses the ray from `p_enu` along unit `dir_enu`.
    bool lineOfSight(const Vector3d& p_enu, const Vector3d& dir_enu) const;

    /// True when `p_enu` is inside a building footprint below its roof.
    bool indoor(const Vector3d& p_enu) const;

    /// Ground height (ENU up) at a horizontal point, from the bases of the
    /// buildings around it: a LOD1 solid stands on the terrain, so its
    /// lowest vertex is the ground there. Inverse-distance weighted over
    /// the buildings within `kGroundRadiusM`, on a `kGroundCellM` raster
    /// built by finalize(). NaN where no building is near.
    double groundUp(double x, double y) const;
    static constexpr double kGroundCellM = 5.0;
    static constexpr double kGroundRadiusM = 60.0;

    /// Direct path and up to `max_reflections` wall reflections (shortest
    /// excess first) of a satellite at `azimuth`, `elevation` (radians),
    /// considering walls within `max_distance_m` horizontally.
    /// With `reflections_when_los` false, reflections are only searched for
    /// a satellite without line of sight (what a receiver would track).
    /// `max_bounces` > 1 adds specular paths off 2..max_bounces walls in a
    /// row (image method), the walls of the chain within
    /// `multi_bounce_distance_m` horizontally of the antenna. In a street
    /// canyon these are the wall-to-wall paths a single bounce misses.
    CityPaths paths(const Vector3d& p_enu, double azimuth, double elevation,
                    int max_reflections = 2, double max_distance_m = 150.0,
                    bool reflections_when_los = true, int max_bounces = 1,
                    double multi_bounce_distance_m = 60.0) const;

    /// Skyline of the buildings seen from `p_enu`: element i is the highest
    /// elevation (radians) of a building top in the azimuth `i * 360 / bins`
    /// degrees (clockwise from north), over the building outlines within
    /// `max_distance_m` horizontally; 0 where no building rises above the
    /// antenna. A satellite above the skyline in its azimuth has line of
    /// sight through the walls (to the azimuth resolution); overhead
    /// structures (addOverhead()) are not part of it.
    std::vector<double> skyline(const Vector3d& p_enu, int bins = 360,
                                double max_distance_m = 300.0) const;

    /// Building outlines (ENU, z ignored) and heights, for drawing.
    const std::vector<Vector3d>& buildingRing(std::size_t i) const { return footprints_[i].ring; }
    double buildingBottom(std::size_t i) const { return footprints_[i].bottom; }
    double buildingTop(std::size_t i) const { return footprints_[i].top; }

private:
    struct Triangle {
        Vector3d a, b, c;
        Vector3d normal;  // unit, horizontal for walls
        int building = -1;
        bool overhead = false;  // addOverhead(): blocks from above, no reflection
        bool reflector = true;  // false: blocks only (LOD2 roofs, installations)
        double z_max = 0.0;     // set by finalize()
        int face = -1;          // source polygon (reflectors), for multiBounce()
    };
    // A reflecting wall polygon: its triangles, plane and horizontal extent.
    struct Face {
        std::vector<int> tris;
        std::vector<Vector3d> verts;
        Vector3d a = Vector3d::Zero();       // a point of the plane
        Vector3d normal = Vector3d::Zero();  // horizontal, unit
        Eigen::Vector2d e0 = Eigen::Vector2d::Zero(), e1 = Eigen::Vector2d::Zero();
        double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    };
    struct Footprint {
        std::vector<Vector3d> ring;  // ENU, z ignored
        double bottom = 0.0;
        double top = 0.0;
        double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    };

    bool rayHitsTriangle(const Triangle& t, const Vector3d& p, const Vector3d& d,
                         double max_t, double* hit_t = nullptr) const;
    bool segmentClear(const Vector3d& p, const Vector3d& d, double max_t, int skip) const;
    static bool insideTriangle(const Triangle& t, const Vector3d& point);
    void multiBounce(const Vector3d& p, const Vector3d& u, int max_bounces, double max_distance_m,
                     std::vector<CityReflection>& out) const;
    std::vector<int> wallsWithin(const Vector3d& p, double max_distance_m) const;
    template <typename Fn>
    void forCellsAlong(double x0, double y0, double dx, double dy, double length, Fn&& fn) const;
    int cellIndex(int ix, int iy) const { return iy * nx_ + ix; }

    std::vector<Triangle> triangles_;
    std::vector<Footprint> footprints_;
    std::vector<std::vector<int>> cells_;       // every triangle (line of sight)
    std::vector<std::vector<int>> wall_cells_;  // reflectors only
    std::vector<std::vector<int>> footprint_cells_;  // footprints by bounding box
    void buildDecks();
    std::unordered_map<std::int64_t, std::vector<double>> decks_;  // by kDeckCellM cell
    double cell_ = 10.0;
    double min_x_ = 0.0, min_y_ = 0.0;
    int nx_ = 0, ny_ = 0;
    double max_up_ = 0.0;
    std::size_t overhead_count_ = 0;
    std::size_t lod2_buildings_ = 0;
    int next_face_ = 0;
    std::vector<Face> faces_;
    std::vector<int> face_of_triangle_;  // reflectors -> faces_ index, else -1
    void buildFaces();
    int insideFace(const Face& f, const Vector3d& point) const;  // triangle index or -1
    void addSurface(const std::vector<Vector3d>& ring, int building, bool reflector);
    void buildGround();
    std::vector<double> ground_;  // raster nodes, NaN without data
    double ground_x0_ = 0.0, ground_y0_ = 0.0;
    int ground_nx_ = 0, ground_ny_ = 0;
    Vector3d origin_ecef_ = Vector3d::Zero();
    double lat0_ = 0.0, lon0_ = 0.0, h0_ = 0.0;
};

}  // namespace models
}  // namespace libgnss
