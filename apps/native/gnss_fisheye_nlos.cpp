// gnss_fisheye_nlos: per-epoch, per-satellite LOS probability from a
// sky-pointing fisheye camera, written in the NLOS weight CSV contract that
// `gnss solve --nlos-weights` reads (tow,sat,los_prob).
//
// Satellite azimuth/elevation come from a `gnss visibility --csv` file, so this
// tool needs no RINEX or ephemeris handling. Each epoch is paired with the
// nearest image of an image list; the satellite is projected into the image
// with the fisheye camera model (fishcam.xml, see
// include/libgnss++/visibility/fisheye_camera.hpp) and looked up in an obstacle
// mask. The mask is either the image itself (a binary sky/obstacle mask, e.g.
// from a sky segmentation network) or, with --opensky, the difference of a
// colour image against an open-sky reference (visibility::maskFisheye).

#include "cli_numbers.hpp"

#include <libgnss++/visibility/fisheye_camera.hpp>
#include <libgnss++/visibility/mask_fisheye.hpp>
#include <libgnss++/visibility/proj_fisheye.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

struct Options {
    std::string visibility_csv;
    std::string images_csv;
    std::string camera_xml;
    std::string opensky_path;
    std::string out_path;
    double heading_deg = 0.0;
    double max_image_dt_s = 0.5;
    int patch_radius_px = 0;
    int mask_threshold = 127;
    bool sky_is_bright = false;
    int diff_threshold = 25;
    int morph_radius = 3;
    double min_elevation_deg = 0.0;
    bool quiet = false;
};

struct VisibilityRow {
    double tow = 0.0;
    std::string satellite;
    double azimuth_deg = 0.0;
    double elevation_deg = 0.0;
};

struct ImageRow {
    double tow = 0.0;
    std::string path;
    bool has_heading = false;
    double heading_deg = 0.0;
};

void printUsage(const char* program_name) {
    std::cout
        << "Usage: " << program_name
        << " --visibility <vis.csv> --images <images.csv> --camera <fishcam.xml> --out <nlos.csv> [options]\n"
        << "\n"
        << "Per-satellite LOS probability from a sky-pointing fisheye camera, written as the\n"
        << "tow,sat,los_prob CSV read by `gnss solve --nlos-weights` (use it with\n"
        << "--nlos-weight-mode exclude|two-tier|continuous).\n"
        << "\n"
        << "Inputs:\n"
        << "  --visibility <csv>       `gnss visibility --csv` output (tow, satellite,\n"
        << "                           azimuth_deg, elevation_deg columns)\n"
        << "  --images <csv>           Image list with columns tow,image[,heading_deg]; relative\n"
        << "                           image paths are resolved against the CSV's directory\n"
        << "  --camera <xml>           Fisheye camera model (fishcam.xml format)\n"
        << "  --out <csv>              Output NLOS weight CSV\n"
        << "\n"
        << "Options:\n"
        << "  --opensky <image>        Images are colour fisheye frames; the obstacle mask is\n"
        << "                           their difference against this open-sky reference.\n"
        << "                           Without it each image is itself a grayscale mask.\n"
        << "  --sky-is-bright          Mask images: pixels above the threshold are sky\n"
        << "                           (default: above the threshold is obstacle)\n"
        << "  --mask-threshold <0-255> Mask binarisation threshold (default: 127)\n"
        << "  --diff-threshold <v>     --opensky colour difference threshold (default: 25)\n"
        << "  --morph-radius <px>      --opensky morphological opening radius (default: 3)\n"
        << "  --heading-deg <deg>      Azimuth of the image top (0 = north up). A heading_deg\n"
        << "                           column in the image list overrides it per image.\n"
        << "  --max-image-dt <s>       Pair an epoch with the nearest image within this time\n"
        << "                           (default: 0.5); epochs without one get no rows\n"
        << "  --patch-radius <px>      los_prob = sky fraction of the disk of this radius around\n"
        << "                           the satellite pixel (default: 0, the single pixel: 0 or 1)\n"
        << "  --min-elevation-deg <d>  Skip satellites below this elevation (default: 0)\n"
        << "  --quiet                  Suppress the summary\n"
        << "  -h, --help               Show this help\n"
        << "\n"
        << "Satellites outside the image and epochs without an image get no row, which\n"
        << "`gnss solve` treats as line-of-sight.\n";
}

[[noreturn]] void argumentError(const std::string& message, const char* program_name) {
    std::cerr << "Argument error: " << message << "\n\n";
    printUsage(program_name);
    std::exit(1);
}

Options parseArguments(int argc, char* argv[]) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= argc) {
                argumentError(arg + " requires a value", argv[0]);
            }
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            std::exit(0);
        } else if (arg == "--visibility") {
            options.visibility_csv = value();
        } else if (arg == "--images") {
            options.images_csv = value();
        } else if (arg == "--camera") {
            options.camera_xml = value();
        } else if (arg == "--out") {
            options.out_path = value();
        } else if (arg == "--opensky") {
            options.opensky_path = value();
        } else if (arg == "--sky-is-bright") {
            options.sky_is_bright = true;
        } else if (arg == "--mask-threshold") {
            options.mask_threshold = libgnss_apps::optionInt(arg, value());
        } else if (arg == "--diff-threshold") {
            options.diff_threshold = libgnss_apps::optionInt(arg, value());
        } else if (arg == "--morph-radius") {
            options.morph_radius = libgnss_apps::optionInt(arg, value());
        } else if (arg == "--heading-deg") {
            options.heading_deg = libgnss_apps::optionDouble(arg, value());
        } else if (arg == "--max-image-dt") {
            options.max_image_dt_s = libgnss_apps::optionDouble(arg, value());
        } else if (arg == "--patch-radius") {
            options.patch_radius_px = libgnss_apps::optionInt(arg, value());
        } else if (arg == "--min-elevation-deg") {
            options.min_elevation_deg = libgnss_apps::optionDouble(arg, value());
        } else if (arg == "--quiet") {
            options.quiet = true;
        } else {
            argumentError("unknown option: " + arg, argv[0]);
        }
    }
    if (options.visibility_csv.empty()) argumentError("--visibility is required", argv[0]);
    if (options.images_csv.empty()) argumentError("--images is required", argv[0]);
    if (options.camera_xml.empty()) argumentError("--camera is required", argv[0]);
    if (options.out_path.empty()) argumentError("--out is required", argv[0]);
    if (options.mask_threshold < 0 || options.mask_threshold > 255) {
        argumentError("--mask-threshold must be within [0, 255]", argv[0]);
    }
    if (options.diff_threshold < 0) argumentError("--diff-threshold must be >= 0", argv[0]);
    if (options.morph_radius < 0) argumentError("--morph-radius must be >= 0", argv[0]);
    if (!(options.max_image_dt_s >= 0.0)) argumentError("--max-image-dt must be >= 0", argv[0]);
    if (options.patch_radius_px < 0) argumentError("--patch-radius must be >= 0", argv[0]);
    return options;
}

std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) return "";
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> cells;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) cells.push_back(trim(cell));
    if (!line.empty() && line.back() == ',') cells.emplace_back();
    return cells;
}

int column(const std::vector<std::string>& header, const std::string& name) {
    for (size_t i = 0; i < header.size(); ++i) {
        if (header[i] == name) return static_cast<int>(i);
    }
    return -1;
}

std::vector<VisibilityRow> readVisibilityCsv(const std::string& path) {
    std::ifstream input(path);
    if (!input.is_open()) throw std::runtime_error("failed to open visibility CSV: " + path);
    std::string line;
    if (!std::getline(input, line)) throw std::runtime_error("empty visibility CSV: " + path);
    const auto header = splitCsv(line);
    const int tow_col = column(header, "tow");
    const int sat_col = column(header, "satellite");
    const int az_col = column(header, "azimuth_deg");
    const int el_col = column(header, "elevation_deg");
    if (tow_col < 0 || sat_col < 0 || az_col < 0 || el_col < 0) {
        throw std::runtime_error(
            "visibility CSV needs tow, satellite, azimuth_deg and elevation_deg columns: " + path);
    }
    const size_t needed = static_cast<size_t>(std::max({tow_col, sat_col, az_col, el_col})) + 1;
    std::vector<VisibilityRow> rows;
    while (std::getline(input, line)) {
        if (trim(line).empty()) continue;
        const auto cells = splitCsv(line);
        if (cells.size() < needed) continue;
        VisibilityRow row;
        try {
            row.tow = std::stod(cells[static_cast<size_t>(tow_col)]);
            row.azimuth_deg = std::stod(cells[static_cast<size_t>(az_col)]);
            row.elevation_deg = std::stod(cells[static_cast<size_t>(el_col)]);
        } catch (const std::exception&) {
            continue;
        }
        row.satellite = cells[static_cast<size_t>(sat_col)];
        if (row.satellite.empty()) continue;
        rows.push_back(row);
    }
    return rows;
}

std::vector<ImageRow> readImageList(const std::string& path) {
    std::ifstream input(path);
    if (!input.is_open()) throw std::runtime_error("failed to open image list: " + path);
    std::string line;
    if (!std::getline(input, line)) throw std::runtime_error("empty image list: " + path);
    const auto header = splitCsv(line);
    const int tow_col = column(header, "tow");
    const int image_col = column(header, "image");
    const int heading_col = column(header, "heading_deg");
    if (tow_col < 0 || image_col < 0) {
        throw std::runtime_error("image list needs tow and image columns: " + path);
    }
    const fs::path base_dir = fs::path(path).parent_path();
    std::vector<ImageRow> rows;
    while (std::getline(input, line)) {
        if (trim(line).empty()) continue;
        const auto cells = splitCsv(line);
        if (cells.size() <= static_cast<size_t>(std::max(tow_col, image_col))) continue;
        ImageRow row;
        try {
            row.tow = std::stod(cells[static_cast<size_t>(tow_col)]);
        } catch (const std::exception&) {
            continue;
        }
        fs::path image_path(cells[static_cast<size_t>(image_col)]);
        if (image_path.empty()) continue;
        if (image_path.is_relative()) image_path = base_dir / image_path;
        row.path = image_path.string();
        if (heading_col >= 0 && static_cast<size_t>(heading_col) < cells.size() &&
            !cells[static_cast<size_t>(heading_col)].empty()) {
            try {
                row.heading_deg = std::stod(cells[static_cast<size_t>(heading_col)]);
                row.has_heading = std::isfinite(row.heading_deg);
            } catch (const std::exception&) {
            }
        }
        rows.push_back(row);
    }
    std::sort(rows.begin(), rows.end(),
              [](const ImageRow& a, const ImageRow& b) { return a.tow < b.tow; });
    return rows;
}

const ImageRow* nearestImage(const std::vector<ImageRow>& images, double tow, double max_dt) {
    if (images.empty()) return nullptr;
    auto it = std::lower_bound(images.begin(), images.end(), tow,
                               [](const ImageRow& row, double t) { return row.tow < t; });
    const ImageRow* best = nullptr;
    double best_dt = max_dt;
    auto consider = [&](std::vector<ImageRow>::const_iterator candidate) {
        const double dt = std::abs(candidate->tow - tow);
        if (dt <= best_dt) {
            best = &*candidate;
            best_dt = dt;
        }
    };
    if (it != images.end()) consider(it);
    if (it != images.begin()) consider(std::prev(it));
    return best;
}

// Obstacle mask (CV_8UC1, 255 = obstacle) of one image.
cv::Mat obstacleMask(const std::string& image_path, const Options& options,
                     const cv::Mat& opensky) {
    if (!opensky.empty()) {
        cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);
        if (image.empty()) throw std::runtime_error("failed to read image: " + image_path);
        if (image.size() != opensky.size()) {
            throw std::runtime_error("image size differs from the --opensky reference: " + image_path);
        }
        return libgnss::visibility::maskFisheye(
            image, opensky, options.diff_threshold, options.morph_radius);
    }
    cv::Mat gray = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
    if (gray.empty()) throw std::runtime_error("failed to read mask image: " + image_path);
    cv::Mat mask;
    cv::threshold(gray, mask, options.mask_threshold, 255,
                  options.sky_is_bright ? cv::THRESH_BINARY_INV : cv::THRESH_BINARY);
    return mask;
}

// Sky fraction of the disk of `radius` pixels around (px, py), inside the image.
double losProbability(const cv::Mat& mask, double px, double py, int radius) {
    const int cx = static_cast<int>(std::lround(px));
    const int cy = static_cast<int>(std::lround(py));
    int sky = 0;
    int total = 0;
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            if (dx * dx + dy * dy > radius * radius) continue;
            const int x = cx + dx;
            const int y = cy + dy;
            if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows) continue;
            ++total;
            if (mask.at<uint8_t>(y, x) == 0) ++sky;
        }
    }
    return total > 0 ? static_cast<double>(sky) / total : 1.0;
}

double wrapDegrees(double degrees) {
    double wrapped = std::fmod(degrees, 360.0);
    if (wrapped < 0.0) wrapped += 360.0;
    return wrapped;
}

}  // namespace

int main(int argc, char* argv[]) {
    const Options options = parseArguments(argc, argv);
    try {
        libgnss::visibility::FisheyeCamera camera;
        if (!camera.loadFromXml(options.camera_xml)) {
            throw std::runtime_error("failed to load camera model: " + options.camera_xml);
        }
        if (camera.fitPolynomial().empty()) {
            throw std::runtime_error("camera model has too few calibration points: " +
                                     options.camera_xml);
        }
        cv::Mat opensky;
        if (!options.opensky_path.empty()) {
            opensky = cv::imread(options.opensky_path, cv::IMREAD_COLOR);
            if (opensky.empty()) {
                throw std::runtime_error("failed to read --opensky image: " + options.opensky_path);
            }
        }

        const auto visibility = readVisibilityCsv(options.visibility_csv);
        const auto images = readImageList(options.images_csv);

        std::ofstream output(options.out_path);
        if (!output.is_open()) throw std::runtime_error("failed to open output: " + options.out_path);
        output << "tow,sat,los_prob,azimuth_deg,elevation_deg,image\n";

        std::map<double, std::vector<const VisibilityRow*>> epochs;
        for (const auto& row : visibility) epochs[row.tow].push_back(&row);

        std::string cached_path;
        cv::Mat cached_mask;
        int epochs_with_image = 0;
        int rows_written = 0;
        int nlos_rows = 0;
        int outside_image = 0;
        for (const auto& [tow, rows] : epochs) {
            const ImageRow* image = nearestImage(images, tow, options.max_image_dt_s);
            if (image == nullptr) continue;
            if (image->path != cached_path) {
                cached_mask = obstacleMask(image->path, options, opensky);
                cached_path = image->path;
            }
            if (cached_mask.cols != camera.width || cached_mask.rows != camera.height) {
                throw std::runtime_error("image size " + std::to_string(cached_mask.cols) + "x" +
                                         std::to_string(cached_mask.rows) +
                                         " differs from the camera model: " + image->path);
            }
            ++epochs_with_image;
            const double heading = image->has_heading ? image->heading_deg : options.heading_deg;
            for (const VisibilityRow* row : rows) {
                if (row->elevation_deg < options.min_elevation_deg) continue;
                const auto projection = libgnss::visibility::projFisheye(
                    {wrapDegrees(row->azimuth_deg - heading)}, {row->elevation_deg}, camera);
                if (projection.valid_idx.empty()) {
                    ++outside_image;
                    continue;
                }
                const double los_prob = losProbability(
                    cached_mask, projection.px[0], projection.py[0], options.patch_radius_px);
                if (los_prob < 0.5) ++nlos_rows;
                ++rows_written;
                output << std::fixed << std::setprecision(3) << tow << ',' << row->satellite << ','
                       << std::setprecision(4) << los_prob << ','
                       << std::setprecision(3) << row->azimuth_deg << ',' << row->elevation_deg
                       << ',' << image->path << '\n';
            }
        }

        if (!options.quiet) {
            std::cout << "Fisheye NLOS summary:\n"
                      << "  epochs: " << epochs.size() << " (with image: " << epochs_with_image << ")\n"
                      << "  rows written: " << rows_written << " (los_prob < 0.5: " << nlos_rows << ")\n"
                      << "  satellites outside the image: " << outside_image << "\n"
                      << "  output: " << options.out_path << "\n";
        }
        if (!visibility.empty() && epochs_with_image == 0) {
            std::cerr << "Warning: no epoch had an image within --max-image-dt "
                      << options.max_image_dt_s << " s\n";
        }
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << "\n";
        return 1;
    }
    return 0;
}
