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
    int samples = 300;
};

struct BodyLengthResult {
    double length = 0.0;
    std::vector<Eigen::Vector3d> keypoints;
    std::vector<Eigen::Vector3d> controls;
    std::vector<Eigen::Vector3d> curve;
};

static std::vector<std::string> splitCSV(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        fields.push_back(item);
    }
    return fields;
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

static BodyLengthResult computeBodyLength(const std::vector<Eigen::Vector3d>& keypoints, int sample_count, std::string& error) {
    BodyLengthResult result;
    result.keypoints = keypoints;

    std::vector<double> knots;
    if (!fitCubicBSpline(keypoints, result.controls, knots, error)) {
        return result;
    }

    sample_count = std::max(sample_count, 8);
    result.curve.reserve(static_cast<std::size_t>(sample_count));
    for (int i = 0; i < sample_count; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(sample_count - 1);
        result.curve.push_back(evaluateBSpline(u, 3, knots, result.controls));
    }

    for (std::size_t i = 1; i < result.curve.size(); ++i) {
        result.length += (result.curve[i] - result.curve[i - 1]).norm();
    }
    return result;
}

static bool saveCurveCSV(const fs::path& path, const std::vector<Eigen::Vector3d>& curve) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "index,t,x,y,z\n";
    for (std::size_t i = 0; i < curve.size(); ++i) {
        const double t = curve.size() <= 1 ? 0.0 : static_cast<double>(i) / static_cast<double>(curve.size() - 1);
        out << i << "," << t << "," << curve[i].x() << "," << curve[i].y() << "," << curve[i].z() << "\n";
    }
    return true;
}

static bool saveControlCSV(const fs::path& path, const std::vector<Eigen::Vector3d>& controls) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "index,x,y,z\n";
    for (std::size_t i = 0; i < controls.size(); ++i) {
        out << i << "," << controls[i].x() << "," << controls[i].y() << "," << controls[i].z() << "\n";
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

static ColorCloudPtr toColorCloud(const std::vector<Eigen::Vector3d>& points, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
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

static bool saveXYZ(const fs::path& path, const std::vector<Eigen::Vector3d>& points) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    for (const auto& p : points) {
        out << p.x() << " " << p.y() << " " << p.z() << "\n";
    }
    return true;
}

static bool saveLengthCSV(const fs::path& path, const fs::path& sample_dir, double length, int sample_count) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "sample,length,spline_degree,curve_samples\n";
    out << sample_dir.filename().string() << "," << length << ",3," << sample_count << "\n";
    return true;
}

static bool processSample(const fs::path& sample_dir, const fs::path& out_dir, const Options& opt, double& length, std::string& error) {
    std::vector<Eigen::Vector3d> keypoints;
    if (!readBKeypoints(sample_dir / "B_keypoints.csv", keypoints, error)) {
        return false;
    }

    BodyLengthResult result = computeBodyLength(keypoints, opt.samples, error);
    if (!error.empty()) {
        return false;
    }
    length = result.length;

    const fs::path sample_out = out_dir / sample_dir.filename();
    fs::create_directories(sample_out);

    saveCurveCSV(sample_out / "body_length_curve.csv", result.curve);
    saveControlCSV(sample_out / "body_length_bspline_controls.csv", result.controls);
    saveXYZ(sample_out / "body_length_curve.xyz", result.curve);
    pcl::io::savePCDFileASCII((sample_out / "body_length_curve.pcd").string(), *toCloud(result.curve));
    pcl::io::savePCDFileASCII((sample_out / "body_length_curve_blue.pcd").string(), *toColorCloud(result.curve, 0, 120, 255));
    saveLengthCSV(sample_out / "body_length_measurement.csv", sample_dir, result.length, opt.samples);

    std::cout << "sample: " << sample_dir << std::endl;
    std::cout << "output: " << sample_out << std::endl;
    std::cout << "body_length: " << result.length << std::endl;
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
        std::cerr << "Usage: BodyLength_BSpline <sample_dir_or_root> [out_dir] "
                  << "[--batch] [--samples n]\n";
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
        } else if (arg == "--samples" && i + 1 < argc) {
            opt.samples = std::max(8, std::stoi(argv[++i]));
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
        double length = 0.0;
        std::string error;
        if (!processSample(opt.input, opt.out_dir, opt, length, error)) {
            std::cerr << error << std::endl;
            return 2;
        }
        return 0;
    }

    const std::vector<fs::path> samples = readBatchSamples(opt.input);
    std::vector<std::pair<fs::path, double>> measurements;
    std::vector<std::string> failures;
    measurements.reserve(samples.size());

    for (std::size_t i = 0; i < samples.size(); ++i) {
        double length = 0.0;
        std::string error;
        if (processSample(samples[i], opt.out_dir, opt, length, error)) {
            measurements.emplace_back(samples[i], length);
        } else {
            failures.push_back(samples[i].string() + ": " + error);
        }
        if ((i + 1) % 20 == 0 || i + 1 == samples.size()) {
            std::cout << "processed " << (i + 1) << "/" << samples.size()
                      << ", ok=" << measurements.size() << ", failures=" << failures.size() << std::endl;
        }
    }

    fs::create_directories(opt.out_dir);
    const fs::path summary_path = opt.out_dir / "body_length_measurements_bspline.csv";
    std::ofstream summary(summary_path);
    summary << "sample,length,spline_degree,curve_samples\n";
    for (const auto& [sample, length] : measurements) {
        summary << sample.filename().string() << "," << length << ",3," << opt.samples << "\n";
    }
    std::cout << "summary: " << summary_path << std::endl;

    if (!failures.empty()) {
        const fs::path failure_path = opt.out_dir / "_body_length_bspline_failures.txt";
        std::ofstream out(failure_path);
        for (const auto& line : failures) {
            out << line << "\n";
        }
        std::cout << "failure log: " << failure_path << std::endl;
    }
    return failures.empty() ? 0 : 2;
}
