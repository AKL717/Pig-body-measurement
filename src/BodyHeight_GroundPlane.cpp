#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fs = std::filesystem;

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;
using ColorPointT = pcl::PointXYZRGB;
using ColorCloudT = pcl::PointCloud<ColorPointT>;
using ColorCloudPtr = ColorCloudT::Ptr;

struct Options {
    fs::path input;
    fs::path out_dir;
    bool out_dir_set = false;
    bool batch = false;
    double max_ground_tilt_deg = 15.0;
    int ground_grid_size = 40;
};

struct Plane {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    double bias = 0.0;
};

struct GroundResult {
    Plane plane;
    std::vector<std::string> used_legs;
    std::vector<Eigen::Vector3d> foot_points;
    double tilt_deg = 0.0;
};

struct HeightResult {
    double withers_height = 0.0;
    double belly_height = 0.0;
    double hip_height = 0.0;
    GroundResult ground;
};

static Eigen::Vector3d toEigen(const PointT& p) {
    return Eigen::Vector3d(p.x, p.y, p.z);
}

static std::vector<std::string> splitCSV(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        fields.push_back(item);
    }
    return fields;
}

static bool loadXYZFile(const fs::path& filename, CloudPtr cloud, std::string& error) {
    std::ifstream infile(filename);
    if (!infile.is_open()) {
        error = "failed to open " + filename.string();
        return false;
    }

    cloud->clear();
    std::string line;
    while (std::getline(infile, line)) {
        std::istringstream iss(line);
        PointT p;
        if (iss >> p.x >> p.y >> p.z) {
            cloud->push_back(p);
        }
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    if (cloud->empty()) {
        error = "empty cloud " + filename.string();
        return false;
    }
    return true;
}

static bool readBKeypoints(const fs::path& path, std::vector<Eigen::Vector3d>& points, std::string& error) {
    std::ifstream in(path);
    if (!in.is_open()) {
        error = "failed to open " + path.string();
        return false;
    }

    std::map<std::string, Eigen::Vector3d> keyed;
    std::string line;
    bool first = true;
    while (std::getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        if (first) {
            first = false;
            if (line.rfind("name,", 0) == 0) {
                continue;
            }
        }
        const auto fields = splitCSV(line);
        if (fields.size() < 4) {
            continue;
        }
        keyed[fields[0]] = Eigen::Vector3d(std::stod(fields[1]), std::stod(fields[2]), std::stod(fields[3]));
    }

    points.clear();
    for (int i = 1; i <= 8; ++i) {
        const std::string name = "B" + std::to_string(i);
        auto it = keyed.find(name);
        if (it == keyed.end()) {
            error = "missing keypoint " + name + " in " + path.string();
            return false;
        }
        points.push_back(it->second);
    }
    return true;
}

static Eigen::Vector3d lowestZPoint(const CloudPtr& cloud) {
    const auto it = std::min_element(cloud->points.begin(), cloud->points.end(),
        [](const PointT& a, const PointT& b) { return a.z < b.z; });
    return toEigen(*it);
}

static Plane fitPlaneLeastSquares(const std::vector<Eigen::Vector3d>& points) {
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
        c += p;
    }
    c /= std::max(1.0, static_cast<double>(points.size()));

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& p : points) {
        const Eigen::Vector3d d = p - c;
        cov += d * d.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
    if (normal.z() < 0.0) {
        normal = -normal;
    }

    Plane plane;
    plane.normal = normal;
    plane.bias = -normal.dot(c);
    return plane;
}

static double planeTiltDeg(const Plane& plane) {
    const double cos_angle = std::clamp(std::abs(plane.normal.z()), 0.0, 1.0);
    constexpr double pi = 3.14159265358979323846;
    return std::acos(cos_angle) * 180.0 / pi;
}

static double meanAbsPlaneResidual(const Plane& plane, const std::vector<Eigen::Vector3d>& points) {
    double sum = 0.0;
    for (const auto& p : points) {
        sum += std::abs(plane.normal.dot(p) + plane.bias);
    }
    return sum / std::max(1.0, static_cast<double>(points.size()));
}

static double pointPlaneDistance(const Plane& plane, const Eigen::Vector3d& point) {
    return std::abs(plane.normal.dot(point) + plane.bias);
}

static Eigen::Vector3d projectPointToPlane(const Plane& plane, const Eigen::Vector3d& point) {
    const double signed_distance = plane.normal.dot(point) + plane.bias;
    return point - signed_distance * plane.normal;
}

static GroundResult chooseGroundPlane(
    const std::vector<std::string>& leg_names,
    const std::vector<Eigen::Vector3d>& foot_points,
    double max_tilt_deg) {
    GroundResult best;
    best.foot_points = foot_points;
    best.used_legs = leg_names;
    best.plane = fitPlaneLeastSquares(foot_points);
    best.tilt_deg = planeTiltDeg(best.plane);
    if (best.tilt_deg <= max_tilt_deg || foot_points.size() <= 3) {
        return best;
    }

    bool found_under_threshold = false;
    double best_score = std::numeric_limits<double>::infinity();
    for (std::size_t excluded = 0; excluded < foot_points.size(); ++excluded) {
        std::vector<Eigen::Vector3d> subset_points;
        std::vector<std::string> subset_names;
        for (std::size_t i = 0; i < foot_points.size(); ++i) {
            if (i == excluded) {
                continue;
            }
            subset_points.push_back(foot_points[i]);
            subset_names.push_back(leg_names[i]);
        }

        GroundResult candidate;
        candidate.foot_points = foot_points;
        candidate.used_legs = subset_names;
        candidate.plane = fitPlaneLeastSquares(subset_points);
        candidate.tilt_deg = planeTiltDeg(candidate.plane);
        const double residual = meanAbsPlaneResidual(candidate.plane, subset_points);
        const bool under_threshold = candidate.tilt_deg <= max_tilt_deg;
        const double score = candidate.tilt_deg + residual * 1000.0;

        if ((under_threshold && !found_under_threshold) ||
            (under_threshold == found_under_threshold && score < best_score)) {
            found_under_threshold = under_threshold;
            best_score = score;
            best = candidate;
        }
    }
    return best;
}

static GroundResult horizontalFallbackGround(
    const std::vector<std::string>& leg_names,
    std::vector<Eigen::Vector3d> foot_points) {
    std::vector<double> zs;
    zs.reserve(foot_points.size());
    for (const auto& p : foot_points) {
        zs.push_back(p.z());
    }
    std::sort(zs.begin(), zs.end());
    const double ground_z = zs[zs.size() / 2];

    GroundResult result;
    result.foot_points = std::move(foot_points);
    result.used_legs = leg_names;
    result.used_legs.push_back("horizontal_xoy_fallback");
    result.plane.normal = Eigen::Vector3d::UnitZ();
    result.plane.bias = -ground_z;
    result.tilt_deg = 0.0;
    return result;
}

static ColorCloudPtr coloredPoints(const std::vector<Eigen::Vector3d>& points, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    ColorCloudPtr cloud(new ColorCloudT);
    for (const auto& p : points) {
        ColorPointT q;
        q.x = static_cast<float>(p.x());
        q.y = static_cast<float>(p.y());
        q.z = static_cast<float>(p.z());
        q.r = r;
        q.g = g;
        q.b = b;
        cloud->push_back(q);
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static ColorCloudPtr verticalLineCloud(
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& lines,
    int samples_per_line,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b) {
    samples_per_line = std::max(2, samples_per_line);
    ColorCloudPtr cloud(new ColorCloudT);
    cloud->reserve(lines.size() * static_cast<std::size_t>(samples_per_line));
    for (const auto& line : lines) {
        for (int i = 0; i < samples_per_line; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(samples_per_line - 1);
            const Eigen::Vector3d p = line.first * (1.0 - t) + line.second * t;
            ColorPointT q;
            q.x = static_cast<float>(p.x());
            q.y = static_cast<float>(p.y());
            q.z = static_cast<float>(p.z());
            q.r = r;
            q.g = g;
            q.b = b;
            cloud->push_back(q);
        }
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static ColorCloudPtr groundPlaneGrid(const Plane& plane, const std::vector<Eigen::Vector3d>& reference_points, int grid_size) {
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto& p : reference_points) {
        min_x = std::min(min_x, p.x());
        max_x = std::max(max_x, p.x());
        min_y = std::min(min_y, p.y());
        max_y = std::max(max_y, p.y());
    }
    const double pad_x = std::max(0.05, 0.15 * (max_x - min_x));
    const double pad_y = std::max(0.05, 0.15 * (max_y - min_y));
    min_x -= pad_x;
    max_x += pad_x;
    min_y -= pad_y;
    max_y += pad_y;

    grid_size = std::max(2, grid_size);
    ColorCloudPtr grid(new ColorCloudT);
    grid->reserve(static_cast<std::size_t>(grid_size * grid_size));
    for (int ix = 0; ix < grid_size; ++ix) {
        const double ax = static_cast<double>(ix) / static_cast<double>(grid_size - 1);
        const double x = min_x + (max_x - min_x) * ax;
        for (int iy = 0; iy < grid_size; ++iy) {
            const double ay = static_cast<double>(iy) / static_cast<double>(grid_size - 1);
            const double y = min_y + (max_y - min_y) * ay;
            double z = 0.0;
            if (std::abs(plane.normal.z()) > 1e-9) {
                z = -(plane.normal.x() * x + plane.normal.y() * y + plane.bias) / plane.normal.z();
            }
            ColorPointT q;
            q.x = static_cast<float>(x);
            q.y = static_cast<float>(y);
            q.z = static_cast<float>(z);
            q.r = 0;
            q.g = 255;
            q.b = 80;
            grid->push_back(q);
        }
    }
    grid->width = static_cast<std::uint32_t>(grid->size());
    grid->height = 1;
    grid->is_dense = true;
    return grid;
}

static bool saveSampleCSV(const fs::path& path, const HeightResult& result) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "name,height\n";
    out << "withers_height," << result.withers_height << "\n";
    out << "belly_height," << result.belly_height << "\n";
    out << "hip_height," << result.hip_height << "\n";
    out << "ground_tilt_deg," << result.ground.tilt_deg << "\n";
    out << "ground_normal_x," << result.ground.plane.normal.x() << "\n";
    out << "ground_normal_y," << result.ground.plane.normal.y() << "\n";
    out << "ground_normal_z," << result.ground.plane.normal.z() << "\n";
    out << "ground_bias," << result.ground.plane.bias << "\n";
    out << "ground_used_legs,";
    for (std::size_t i = 0; i < result.ground.used_legs.size(); ++i) {
        if (i > 0) {
            out << "|";
        }
        out << result.ground.used_legs[i];
    }
    out << "\n";
    return true;
}

static bool saveVerticalLineCSV(
    const fs::path& path,
    const std::vector<std::string>& names,
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& lines,
    const Plane& plane) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "name,keypoint_x,keypoint_y,keypoint_z,ground_x,ground_y,ground_z,distance\n";
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const auto& a = lines[i].first;
        const auto& b = lines[i].second;
        out << names[i] << ","
            << a.x() << "," << a.y() << "," << a.z() << ","
            << b.x() << "," << b.y() << "," << b.z() << ","
            << pointPlaneDistance(plane, a) << "\n";
    }
    return true;
}

static bool processSample(const fs::path& sample_dir, const fs::path& out_dir, const Options& opt, HeightResult& result, std::string& error) {
    std::vector<Eigen::Vector3d> b;
    if (!readBKeypoints(sample_dir / "B_keypoints.csv", b, error)) {
        return false;
    }

    const std::vector<std::pair<std::string, std::string>> leg_files = {
        { "frontleg_a", "frontleg_a_1.txt" },
        { "frontleg_b", "frontleg_b_1.txt" },
        { "behindleg_a", "behindleg_a_1.txt" },
        { "behindleg_b", "behindleg_b_1.txt" },
    };

    std::vector<std::string> leg_names;
    std::vector<Eigen::Vector3d> foot_points;
    const fs::path ann = sample_dir / "Annotations";
    for (const auto& [leg_name, file_name] : leg_files) {
        CloudPtr leg(new CloudT);
        std::string leg_error;
        if (!loadXYZFile(ann / file_name, leg, leg_error)) {
            continue;
        }
        leg_names.push_back(leg_name);
        foot_points.push_back(lowestZPoint(leg));
    }
    if (foot_points.empty()) {
        error = "no leg clouds are available for ground plane fitting";
        return false;
    }

    if (foot_points.size() < 3) {
        result.ground = horizontalFallbackGround(leg_names, foot_points);
    } else {
        result.ground = chooseGroundPlane(leg_names, foot_points, opt.max_ground_tilt_deg);
    }
    result.withers_height = pointPlaneDistance(result.ground.plane, b[3]);
    result.belly_height = pointPlaneDistance(result.ground.plane, b[4]);
    result.hip_height = pointPlaneDistance(result.ground.plane, b[5]);
    const std::vector<std::string> vertical_names = { "withers_B4", "belly_B5", "hip_B6" };
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> vertical_lines = {
        { b[3], projectPointToPlane(result.ground.plane, b[3]) },
        { b[4], projectPointToPlane(result.ground.plane, b[4]) },
        { b[5], projectPointToPlane(result.ground.plane, b[5]) },
    };

    const fs::path sample_out = out_dir / sample_dir.filename();
    const fs::path debug_out = sample_out / "height_debug";
    fs::create_directories(debug_out);
    saveSampleCSV(sample_out / "body_height_measurement.csv", result);
    saveVerticalLineCSV(debug_out / "height_vertical_lines.csv", vertical_names, vertical_lines, result.ground.plane);
    pcl::io::savePCDFileASCII((debug_out / "ground_foot_points_red.pcd").string(), *coloredPoints(result.ground.foot_points, 255, 0, 0));
    pcl::io::savePCDFileASCII((debug_out / "ground_plane_green.pcd").string(), *groundPlaneGrid(result.ground.plane, result.ground.foot_points, opt.ground_grid_size));
    pcl::io::savePCDFileASCII((debug_out / "height_vertical_lines_yellow.pcd").string(), *verticalLineCloud(vertical_lines, 80, 255, 255, 0));
    for (std::size_t i = 0; i < vertical_lines.size(); ++i) {
        const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> single_line = { vertical_lines[i] };
        pcl::io::savePCDFileASCII((debug_out / (vertical_names[i] + "_vertical_line_yellow.pcd")).string(), *verticalLineCloud(single_line, 80, 255, 255, 0));
    }

    std::cout << "sample: " << sample_dir << std::endl;
    std::cout << "output: " << sample_out << std::endl;
    std::cout << "withers_height: " << result.withers_height << std::endl;
    std::cout << "belly_height: " << result.belly_height << std::endl;
    std::cout << "hip_height: " << result.hip_height << std::endl;
    std::cout << "ground_tilt_deg: " << result.ground.tilt_deg << std::endl;
    return true;
}

static std::vector<fs::path> readBatchSamples(const fs::path& root) {
    std::vector<fs::path> samples;
    const fs::path list_path = root / "_complete_samples.txt";
    if (fs::exists(list_path)) {
        std::ifstream in(list_path);
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty()) {
                samples.emplace_back(line);
            }
        }
        return samples;
    }

    for (const auto& entry : fs::directory_iterator(root)) {
        if (entry.is_directory() && fs::exists(entry.path() / "B_keypoints.csv")) {
            samples.push_back(entry.path());
        }
    }
    std::sort(samples.begin(), samples.end());
    return samples;
}

static Options parseArgs(int argc, char** argv) {
    Options opt;
    if (argc < 2) {
        std::cerr << "Usage: BodyHeight_GroundPlane <sample_dir_or_root> [out_dir] "
                  << "[--batch] [--max-ground-tilt-deg d] [--ground-grid-size n]\n";
        std::exit(1);
    }
    opt.input = argv[1];
    if (argc >= 3 && std::string(argv[2]).rfind("--", 0) != 0) {
        opt.out_dir = argv[2];
        opt.out_dir_set = true;
    }
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--batch") {
            opt.batch = true;
        } else if (arg == "--max-ground-tilt-deg" && i + 1 < argc) {
            opt.max_ground_tilt_deg = std::stod(argv[++i]);
        } else if (arg == "--ground-grid-size" && i + 1 < argc) {
            opt.ground_grid_size = std::max(2, std::stoi(argv[++i]));
        }
    }
    if (!opt.out_dir_set) {
        opt.out_dir = opt.batch ? opt.input : opt.input.parent_path();
    }
    return opt;
}

int main(int argc, char** argv) {
    const Options opt = parseArgs(argc, argv);
    if (!opt.batch) {
        HeightResult result;
        std::string error;
        if (!processSample(opt.input, opt.out_dir, opt, result, error)) {
            std::cerr << error << std::endl;
            return 2;
        }
        return 0;
    }

    const std::vector<fs::path> samples = readBatchSamples(opt.input);
    std::vector<std::pair<fs::path, HeightResult>> all_results;
    std::vector<std::string> failures;
    all_results.reserve(samples.size());

    for (std::size_t i = 0; i < samples.size(); ++i) {
        HeightResult result;
        std::string error;
        if (processSample(samples[i], opt.out_dir, opt, result, error)) {
            all_results.emplace_back(samples[i], result);
        } else {
            failures.push_back(samples[i].string() + ": " + error);
        }
        if ((i + 1) % 20 == 0 || i + 1 == samples.size()) {
            std::cout << "processed " << (i + 1) << "/" << samples.size()
                      << ", ok=" << all_results.size() << ", failures=" << failures.size() << std::endl;
        }
    }

    fs::create_directories(opt.out_dir);
    const fs::path summary_path = opt.out_dir / "body_height_measurements.csv";
    std::ofstream summary(summary_path);
    summary << "sample,withers_height,belly_height,hip_height,ground_tilt_deg,ground_normal_x,ground_normal_y,ground_normal_z,used_legs\n";
    for (const auto& [sample, result] : all_results) {
        summary << sample.filename().string() << ","
                << result.withers_height << ","
                << result.belly_height << ","
                << result.hip_height << ","
                << result.ground.tilt_deg << ","
                << result.ground.plane.normal.x() << ","
                << result.ground.plane.normal.y() << ","
                << result.ground.plane.normal.z() << ",";
        for (std::size_t i = 0; i < result.ground.used_legs.size(); ++i) {
            if (i > 0) {
                summary << "|";
            }
            summary << result.ground.used_legs[i];
        }
        summary << "\n";
    }
    std::cout << "summary: " << summary_path << std::endl;

    const fs::path failure_path = opt.out_dir / "_body_height_failures.txt";
    if (!failures.empty()) {
        std::ofstream out(failure_path);
        for (const auto& line : failures) {
            out << line << "\n";
        }
        std::cout << "failure log: " << failure_path << std::endl;
    } else if (fs::exists(failure_path)) {
        fs::remove(failure_path);
    }
    return failures.empty() ? 0 : 2;
}
