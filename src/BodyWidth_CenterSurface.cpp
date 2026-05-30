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
    int curve_samples = 160;
    int surface_layers = 80;
};

struct SideExtreme {
    bool valid = false;
    double distance = 0.0;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
    Eigen::Vector3d surface_point = Eigen::Vector3d::Zero();
};

struct WidthResult {
    std::string name;
    double width = 0.0;
    SideExtreme left;
    SideExtreme right;
    std::vector<Eigen::Vector3d> center_curve;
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

static std::vector<double> chordParameters(const std::vector<Eigen::Vector3d>& points) {
    std::vector<double> t(points.size(), 0.0);
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += (points[i] - points[i - 1]).norm();
        t[i] = total;
    }
    if (total <= 1e-12) {
        for (std::size_t i = 0; i < points.size(); ++i) {
            t[i] = static_cast<double>(i) / static_cast<double>(points.size() - 1);
        }
        return t;
    }
    for (double& v : t) {
        v /= total;
    }
    t.front() = 0.0;
    t.back() = 1.0;
    return t;
}

static std::vector<double> averagedClampedKnots(const std::vector<double>& t, int degree) {
    const int control_count = static_cast<int>(t.size());
    const int n = control_count - 1;
    std::vector<double> knots(control_count + degree + 1, 0.0);
    for (int i = 0; i <= degree; ++i) {
        knots[i] = 0.0;
        knots[n + 1 + i] = 1.0;
    }
    for (int j = 1; j <= n - degree; ++j) {
        double sum = 0.0;
        for (int i = j; i <= j + degree - 1; ++i) {
            sum += t[static_cast<std::size_t>(i)];
        }
        knots[static_cast<std::size_t>(j + degree)] = sum / static_cast<double>(degree);
    }
    return knots;
}

static double basis(int i, int degree, double u, const std::vector<double>& knots, int last_control) {
    if (degree == 0) {
        const bool in_span = knots[static_cast<std::size_t>(i)] <= u && u < knots[static_cast<std::size_t>(i + 1)];
        const bool at_end = std::abs(u - 1.0) <= 1e-12 && i == last_control;
        return (in_span || at_end) ? 1.0 : 0.0;
    }

    double value = 0.0;
    const double left_den = knots[static_cast<std::size_t>(i + degree)] - knots[static_cast<std::size_t>(i)];
    const double right_den = knots[static_cast<std::size_t>(i + degree + 1)] - knots[static_cast<std::size_t>(i + 1)];
    if (left_den > 1e-12) {
        value += ((u - knots[static_cast<std::size_t>(i)]) / left_den) *
            basis(i, degree - 1, u, knots, last_control);
    }
    if (right_den > 1e-12) {
        value += ((knots[static_cast<std::size_t>(i + degree + 1)] - u) / right_den) *
            basis(i + 1, degree - 1, u, knots, last_control);
    }
    return value;
}

static Eigen::Vector3d evaluateBSpline(
    double u,
    int degree,
    const std::vector<double>& knots,
    const std::vector<Eigen::Vector3d>& controls) {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    const int last_control = static_cast<int>(controls.size()) - 1;
    for (int i = 0; i <= last_control; ++i) {
        p += basis(i, degree, u, knots, last_control) * controls[static_cast<std::size_t>(i)];
    }
    return p;
}

static bool fitCubicBSpline(
    const std::vector<Eigen::Vector3d>& points,
    std::vector<Eigen::Vector3d>& controls,
    std::vector<double>& knots,
    std::string& error) {
    constexpr int degree = 3;
    if (points.size() < 4) {
        error = "cubic B-spline needs at least 4 points";
        return false;
    }

    const int n = static_cast<int>(points.size());
    const std::vector<double> params = chordParameters(points);
    knots = averagedClampedKnots(params, degree);

    Eigen::MatrixXd a(n, n);
    for (int r = 0; r < n; ++r) {
        for (int c = 0; c < n; ++c) {
            a(r, c) = basis(c, degree, params[static_cast<std::size_t>(r)], knots, n - 1);
        }
    }

    Eigen::MatrixXd d(n, 3);
    for (int r = 0; r < n; ++r) {
        d.row(r) = points[static_cast<std::size_t>(r)].transpose();
    }

    const Eigen::FullPivLU<Eigen::MatrixXd> lu(a);
    if (!lu.isInvertible()) {
        error = "B-spline interpolation matrix is singular";
        return false;
    }

    const Eigen::MatrixXd c = lu.solve(d);
    controls.clear();
    controls.reserve(points.size());
    for (int r = 0; r < n; ++r) {
        controls.emplace_back(c(r, 0), c(r, 1), c(r, 2));
    }
    return true;
}

static std::vector<Eigen::Vector3d> sampleCurveSegment(
    const std::vector<double>& params,
    const std::vector<double>& knots,
    const std::vector<Eigen::Vector3d>& controls,
    int start_keypoint_index,
    int end_keypoint_index,
    int sample_count) {
    const double u0 = params[static_cast<std::size_t>(start_keypoint_index)];
    const double u1 = params[static_cast<std::size_t>(end_keypoint_index)];
    sample_count = std::max(sample_count, 16);

    std::vector<Eigen::Vector3d> curve;
    curve.reserve(static_cast<std::size_t>(sample_count));
    for (int i = 0; i < sample_count; ++i) {
        const double a = static_cast<double>(i) / static_cast<double>(sample_count - 1);
        curve.push_back(evaluateBSpline(u0 + (u1 - u0) * a, 3, knots, controls));
    }
    return curve;
}

static double cross2D(const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    return a.x() * b.y() - a.y() * b.x();
}

static void updateExtreme(SideExtreme& extreme, double distance, const Eigen::Vector3d& point, const Eigen::Vector3d& surface_point) {
    if (!extreme.valid || distance > extreme.distance) {
        extreme.valid = true;
        extreme.distance = distance;
        extreme.point = point;
        extreme.surface_point = surface_point;
    }
}

static void measurePointToVerticalCurve(
    const Eigen::Vector3d& point,
    const std::vector<Eigen::Vector3d>& curve,
    double& signed_distance,
    Eigen::Vector3d& surface_point) {
    double best = std::numeric_limits<double>::infinity();
    double best_sign = 1.0;
    Eigen::Vector3d best_surface = curve.front();
    const Eigen::Vector2d pxy(point.x(), point.y());

    for (std::size_t i = 0; i + 1 < curve.size(); ++i) {
        const Eigen::Vector2d a(curve[i].x(), curve[i].y());
        const Eigen::Vector2d b(curve[i + 1].x(), curve[i + 1].y());
        const Eigen::Vector2d ab = b - a;
        const double denom = ab.squaredNorm();
        if (denom <= 1e-14) {
            continue;
        }
        const double t = std::clamp((pxy - a).dot(ab) / denom, 0.0, 1.0);
        const Eigen::Vector2d q = a + t * ab;
        const Eigen::Vector2d diff = pxy - q;
        const double d = diff.norm();
        if (d < best) {
            best = d;
            const double cross = cross2D(ab, diff);
            best_sign = cross >= 0.0 ? 1.0 : -1.0;
            best_surface = curve[i] + (curve[i + 1] - curve[i]) * t;
            best_surface.z() = point.z();
        }
    }

    signed_distance = best_sign * best;
    surface_point = best_surface;
}

static WidthResult computeWidth(
    const std::string& name,
    const CloudPtr& cloud,
    const std::vector<Eigen::Vector3d>& center_curve) {
    WidthResult result;
    result.name = name;
    result.center_curve = center_curve;

    for (const auto& p : cloud->points) {
        double signed_distance = 0.0;
        Eigen::Vector3d surface_point;
        const Eigen::Vector3d point = toEigen(p);
        measurePointToVerticalCurve(point, center_curve, signed_distance, surface_point);
        if (signed_distance >= 0.0) {
            updateExtreme(result.left, std::abs(signed_distance), point, surface_point);
        } else {
            updateExtreme(result.right, std::abs(signed_distance), point, surface_point);
        }
    }

    result.width = (result.left.valid ? result.left.distance : 0.0) +
        (result.right.valid ? result.right.distance : 0.0);
    return result;
}

static bool saveCurveCSV(const fs::path& path, const std::vector<Eigen::Vector3d>& curve) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "index,x,y,z\n";
    for (std::size_t i = 0; i < curve.size(); ++i) {
        out << i << "," << curve[i].x() << "," << curve[i].y() << "," << curve[i].z() << "\n";
    }
    return true;
}

static CloudPtr toCloud(const std::vector<Eigen::Vector3d>& points) {
    CloudPtr cloud(new CloudT);
    cloud->reserve(points.size());
    for (const auto& p : points) {
        cloud->push_back(PointT(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static ColorCloudPtr coloredCurve(const std::vector<Eigen::Vector3d>& points, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    ColorCloudPtr cloud(new ColorCloudT);
    cloud->reserve(points.size());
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

static std::pair<double, double> zRange(const CloudPtr& cloud) {
    double z_min = std::numeric_limits<double>::infinity();
    double z_max = -std::numeric_limits<double>::infinity();
    for (const auto& p : cloud->points) {
        z_min = std::min(z_min, static_cast<double>(p.z));
        z_max = std::max(z_max, static_cast<double>(p.z));
    }
    return { z_min, z_max };
}

static ColorCloudPtr verticalSurfaceCloud(
    const std::vector<Eigen::Vector3d>& center_curve,
    const CloudPtr& source_cloud,
    int layers,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b) {
    const auto [z_min, z_max] = zRange(source_cloud);
    layers = std::max(layers, 2);

    ColorCloudPtr surface(new ColorCloudT);
    surface->reserve(center_curve.size() * static_cast<std::size_t>(layers));
    for (const auto& c : center_curve) {
        for (int i = 0; i < layers; ++i) {
            const double a = static_cast<double>(i) / static_cast<double>(layers - 1);
            ColorPointT p;
            p.x = static_cast<float>(c.x());
            p.y = static_cast<float>(c.y());
            p.z = static_cast<float>(z_min + (z_max - z_min) * a);
            p.r = r;
            p.g = g;
            p.b = b;
            surface->push_back(p);
        }
    }
    surface->width = static_cast<std::uint32_t>(surface->size());
    surface->height = 1;
    surface->is_dense = true;
    return surface;
}

static ColorCloudPtr mergeColorClouds(const std::vector<ColorCloudPtr>& clouds) {
    ColorCloudPtr merged(new ColorCloudT);
    for (const auto& cloud : clouds) {
        *merged += *cloud;
    }
    merged->width = static_cast<std::uint32_t>(merged->size());
    merged->height = 1;
    merged->is_dense = true;
    return merged;
}

static ColorCloudPtr widthDebugCloud(const std::vector<WidthResult>& results) {
    ColorCloudPtr cloud(new ColorCloudT);
    for (const auto& r : results) {
        const std::vector<SideExtreme> extremes = { r.left, r.right };
        for (const auto& e : extremes) {
            if (!e.valid) {
                continue;
            }
            ColorPointT p;
            p.x = static_cast<float>(e.point.x());
            p.y = static_cast<float>(e.point.y());
            p.z = static_cast<float>(e.point.z());
            p.r = 255;
            p.g = 0;
            p.b = 0;
            cloud->push_back(p);

            ColorPointT s;
            s.x = static_cast<float>(e.surface_point.x());
            s.y = static_cast<float>(e.surface_point.y());
            s.z = static_cast<float>(e.surface_point.z());
            s.r = 0;
            s.g = 255;
            s.b = 0;
            cloud->push_back(s);
        }
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static void writeOneResult(std::ofstream& out, const WidthResult& r) {
    out << r.name << "," << r.width << ","
        << r.left.distance << "," << r.right.distance << ","
        << r.left.point.x() << "," << r.left.point.y() << "," << r.left.point.z() << ","
        << r.right.point.x() << "," << r.right.point.y() << "," << r.right.point.z() << "\n";
}

static bool saveSampleMeasurementCSV(const fs::path& path, const std::vector<WidthResult>& results) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "name,width,left_distance,right_distance,left_x,left_y,left_z,right_x,right_y,right_z\n";
    for (const auto& r : results) {
        writeOneResult(out, r);
    }
    return true;
}

static bool processSample(const fs::path& sample_dir, const fs::path& out_dir, const Options& opt, std::vector<WidthResult>& results, std::string& error) {
    std::vector<Eigen::Vector3d> keypoints;
    if (!readBKeypoints(sample_dir / "B_keypoints.csv", keypoints, error)) {
        return false;
    }

    std::vector<Eigen::Vector3d> controls;
    std::vector<double> knots;
    if (!fitCubicBSpline(keypoints, controls, knots, error)) {
        return false;
    }
    const std::vector<double> params = chordParameters(keypoints);

    CloudPtr frontpart(new CloudT), middlepart(new CloudT), ass(new CloudT);
    const fs::path ann = sample_dir / "Annotations";
    if (!loadXYZFile(ann / "frontpart_1.txt", frontpart, error) ||
        !loadXYZFile(ann / "middlepart_1.txt", middlepart, error) ||
        !loadXYZFile(ann / "ass_1.txt", ass, error)) {
        return false;
    }

    results.clear();
    results.push_back(computeWidth("chest_width", frontpart, sampleCurveSegment(params, knots, controls, 1, 3, opt.curve_samples)));
    results.push_back(computeWidth("belly_width", middlepart, sampleCurveSegment(params, knots, controls, 3, 5, opt.curve_samples)));
    results.push_back(computeWidth("hip_width", ass, sampleCurveSegment(params, knots, controls, 5, 7, opt.curve_samples)));

    const fs::path sample_out = out_dir / sample_dir.filename();
    const fs::path debug_out = sample_out / "width_debug";
    fs::create_directories(debug_out);
    saveSampleMeasurementCSV(sample_out / "body_width_measurement.csv", results);

    std::vector<ColorCloudPtr> surface_clouds;
    surface_clouds.reserve(results.size());
    const std::vector<CloudPtr> part_clouds = { frontpart, middlepart, ass };
    for (std::size_t i = 0; i < results.size(); ++i) {
        const auto& r = results[i];
        saveCurveCSV(debug_out / (r.name + "_center_curve.csv"), r.center_curve);
        pcl::io::savePCDFileASCII((debug_out / (r.name + "_center_curve.pcd")).string(), *toCloud(r.center_curve));
        pcl::io::savePCDFileASCII((debug_out / (r.name + "_center_curve_blue.pcd")).string(), *coloredCurve(r.center_curve, 0, 120, 255));

        ColorCloudPtr surface = verticalSurfaceCloud(r.center_curve, part_clouds[i], opt.surface_layers, 0, 255, 80);
        surface_clouds.push_back(surface);
        pcl::io::savePCDFileASCII((debug_out / (r.name + "_center_surface_green.pcd")).string(), *surface);
    }
    pcl::io::savePCDFileASCII((sample_out / "body_width_extreme_points_red_green.pcd").string(), *widthDebugCloud(results));
    pcl::io::savePCDFileASCII((sample_out / "body_width_center_surfaces_green.pcd").string(), *mergeColorClouds(surface_clouds));

    std::cout << "sample: " << sample_dir << std::endl;
    std::cout << "output: " << sample_out << std::endl;
    for (const auto& r : results) {
        std::cout << r.name << ": " << r.width
                  << " (left=" << r.left.distance << ", right=" << r.right.distance << ")" << std::endl;
    }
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
        std::cerr << "Usage: BodyWidth_CenterSurface <sample_dir_or_root> [out_dir] "
                  << "[--batch] [--curve-samples n] [--surface-layers n]\n";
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
        } else if (arg == "--curve-samples" && i + 1 < argc) {
            opt.curve_samples = std::max(16, std::stoi(argv[++i]));
        } else if (arg == "--surface-layers" && i + 1 < argc) {
            opt.surface_layers = std::max(2, std::stoi(argv[++i]));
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
        std::vector<WidthResult> results;
        std::string error;
        if (!processSample(opt.input, opt.out_dir, opt, results, error)) {
            std::cerr << error << std::endl;
            return 2;
        }
        return 0;
    }

    const std::vector<fs::path> samples = readBatchSamples(opt.input);
    std::vector<std::string> failures;
    std::vector<std::pair<fs::path, std::vector<WidthResult>>> all_results;
    all_results.reserve(samples.size());

    for (std::size_t i = 0; i < samples.size(); ++i) {
        std::vector<WidthResult> results;
        std::string error;
        if (processSample(samples[i], opt.out_dir, opt, results, error)) {
            all_results.emplace_back(samples[i], results);
        } else {
            failures.push_back(samples[i].string() + ": " + error);
        }
        if ((i + 1) % 20 == 0 || i + 1 == samples.size()) {
            std::cout << "processed " << (i + 1) << "/" << samples.size()
                      << ", ok=" << all_results.size() << ", failures=" << failures.size() << std::endl;
        }
    }

    fs::create_directories(opt.out_dir);
    const fs::path summary_path = opt.out_dir / "body_width_measurements.csv";
    std::ofstream summary(summary_path);
    summary << "sample,chest_width,chest_left,chest_right,belly_width,belly_left,belly_right,hip_width,hip_left,hip_right\n";
    for (const auto& [sample, results] : all_results) {
        summary << sample.filename().string();
        for (const auto& r : results) {
            summary << "," << r.width << "," << r.left.distance << "," << r.right.distance;
        }
        summary << "\n";
    }
    std::cout << "summary: " << summary_path << std::endl;

    if (!failures.empty()) {
        const fs::path failure_path = opt.out_dir / "_body_width_failures.txt";
        std::ofstream out(failure_path);
        for (const auto& line : failures) {
            out << line << "\n";
        }
        std::cout << "failure log: " << failure_path << std::endl;
    }
    return failures.empty() ? 0 : 2;
}
