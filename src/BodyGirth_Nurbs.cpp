#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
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
    double slice_thickness = 0.005;
    int angle_bins = 240;
    int nurbs_control_points = 64;
    int smooth_window = 5;
    int curve_samples = 720;
};

struct Plane {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitX();
    double bias = 0.0;
};

struct GirthResult {
    std::string name;
    double girth = 0.0;
    std::size_t slice_points = 0;
    std::size_t boundary_points = 0;
    std::size_t control_points = 0;
    std::vector<Eigen::Vector3d> curve3d;
    std::vector<Eigen::Vector2d> projection;
    std::vector<Eigen::Vector2d> boundary;
    std::vector<Eigen::Vector2d> nurbs_controls;
    std::vector<Eigen::Vector2d> nurbs2d;
};

static Eigen::Vector3d toEigen(const PointT& p) {
    return Eigen::Vector3d(p.x, p.y, p.z);
}

static PointT toPoint(const Eigen::Vector3d& p) {
    return PointT(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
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

static Eigen::Vector3d centroid(const CloudPtr& cloud) {
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (const auto& p : cloud->points) {
        c += toEigen(p);
    }
    return c / std::max(1.0, static_cast<double>(cloud->size()));
}

static CloudPtr mergeClouds(const std::vector<CloudPtr>& clouds) {
    CloudPtr merged(new CloudT);
    for (const auto& cloud : clouds) {
        *merged += *cloud;
    }
    merged->width = static_cast<std::uint32_t>(merged->size());
    merged->height = 1;
    merged->is_dense = true;
    return merged;
}

static void sampleCloud(const CloudPtr& cloud, std::size_t max_points, std::vector<Eigen::Vector3d>& out, std::mt19937& rng) {
    out.clear();
    if (cloud->size() <= max_points) {
        out.reserve(cloud->size());
        for (const auto& p : cloud->points) {
            out.push_back(toEigen(p));
        }
        return;
    }

    std::vector<std::size_t> indices(cloud->size());
    std::iota(indices.begin(), indices.end(), 0);
    std::shuffle(indices.begin(), indices.end(), rng);
    out.reserve(max_points);
    for (std::size_t i = 0; i < max_points; ++i) {
        out.push_back(toEigen(cloud->points[indices[i]]));
    }
}

static Plane fitLinearSVMPlane(const CloudPtr& negative_cloud, const CloudPtr& positive_cloud) {
    std::mt19937 rng(7);
    std::vector<Eigen::Vector3d> neg, pos;
    sampleCloud(negative_cloud, 6000, neg, rng);
    sampleCloud(positive_cloud, 6000, pos, rng);

    const std::size_t n = neg.size() + pos.size();
    Eigen::MatrixXd x(n, 3);
    Eigen::VectorXd y(n);
    for (std::size_t i = 0; i < neg.size(); ++i) {
        x.row(static_cast<Eigen::Index>(i)) = neg[i].transpose();
        y(static_cast<Eigen::Index>(i)) = -1.0;
    }
    for (std::size_t i = 0; i < pos.size(); ++i) {
        x.row(static_cast<Eigen::Index>(neg.size() + i)) = pos[i].transpose();
        y(static_cast<Eigen::Index>(neg.size() + i)) = 1.0;
    }

    Eigen::RowVector3d mean = x.colwise().mean();
    Eigen::RowVector3d stddev;
    for (int c = 0; c < 3; ++c) {
        const Eigen::ArrayXd diff = x.col(c).array() - mean(c);
        stddev(c) = std::sqrt((diff * diff).mean()) + 1e-9;
        x.col(c) = (x.col(c).array() - mean(c)) / stddev(c);
    }

    Eigen::Vector3d pos_mean = Eigen::Vector3d::Zero();
    Eigen::Vector3d neg_mean = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < n; ++i) {
        if (y(static_cast<Eigen::Index>(i)) > 0.0) {
            pos_mean += x.row(static_cast<Eigen::Index>(i)).transpose();
        } else {
            neg_mean += x.row(static_cast<Eigen::Index>(i)).transpose();
        }
    }
    pos_mean /= std::max(1.0, static_cast<double>(pos.size()));
    neg_mean /= std::max(1.0, static_cast<double>(neg.size()));

    Eigen::Vector3d w = pos_mean - neg_mean;
    double b = -0.5 * w.dot(pos_mean + neg_mean);
    constexpr double l2 = 0.01;
    constexpr double lr0 = 0.04;

    for (int iter = 0; iter < 1200; ++iter) {
        Eigen::Vector3d grad_w = l2 * w;
        double grad_b = 0.0;
        int active_count = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const Eigen::Vector3d xi = x.row(static_cast<Eigen::Index>(i)).transpose();
            const double yi = y(static_cast<Eigen::Index>(i));
            const double margin = yi * (w.dot(xi) + b);
            if (margin < 1.0) {
                grad_w -= yi * xi;
                grad_b -= yi;
                ++active_count;
            }
        }
        if (active_count > 0) {
            grad_w /= static_cast<double>(active_count);
            grad_b /= static_cast<double>(active_count);
        }
        const double lr = lr0 / std::sqrt(1.0 + 0.01 * static_cast<double>(iter));
        w -= lr * grad_w;
        b -= lr * grad_b;
    }

    Eigen::Vector3d w_orig;
    w_orig.x() = w.x() / stddev(0);
    w_orig.y() = w.y() / stddev(1);
    w_orig.z() = w.z() / stddev(2);
    double b_orig = b - w.x() * mean(0) / stddev(0) - w.y() * mean(1) / stddev(1) - w.z() * mean(2) / stddev(2);

    const double norm = w_orig.norm() + 1e-12;
    Plane plane;
    plane.normal = w_orig / norm;
    plane.bias = b_orig / norm;
    return plane;
}

static Eigen::Vector3d orientedNormal(Eigen::Vector3d normal, const Eigen::Vector3d& desired_direction) {
    normal.normalize();
    Eigen::Vector3d desired = desired_direction;
    if (desired.norm() <= 1e-12) {
        return normal;
    }
    desired.normalize();
    return normal.dot(desired) >= 0.0 ? normal : -normal;
}

static CloudPtr sliceOneSided(
    const CloudPtr& cloud,
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& normal,
    double thickness) {
    CloudPtr slice(new CloudT);
    for (const auto& p : cloud->points) {
        const double d = normal.dot(toEigen(p) - center);
        if (d >= 0.0 && d <= thickness) {
            slice->push_back(p);
        }
    }
    slice->width = static_cast<std::uint32_t>(slice->size());
    slice->height = 1;
    slice->is_dense = true;
    return slice;
}

static CloudPtr sliceCentered(
    const CloudPtr& cloud,
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& normal,
    double thickness) {
    CloudPtr slice(new CloudT);
    const double half = 0.5 * thickness;
    for (const auto& p : cloud->points) {
        const double d = normal.dot(toEigen(p) - center);
        if (std::abs(d) <= half) {
            slice->push_back(p);
        }
    }
    slice->width = static_cast<std::uint32_t>(slice->size());
    slice->height = 1;
    slice->is_dense = true;
    return slice;
}

static std::vector<Eigen::Vector2d> projectYOZ(const CloudPtr& cloud) {
    std::vector<Eigen::Vector2d> projected;
    projected.reserve(cloud->size());
    for (const auto& p : cloud->points) {
        projected.emplace_back(p.y, p.z);
    }
    return projected;
}

static Eigen::Vector2d centroid2D(const std::vector<Eigen::Vector2d>& points) {
    Eigen::Vector2d c = Eigen::Vector2d::Zero();
    for (const auto& p : points) {
        c += p;
    }
    return c / std::max(1.0, static_cast<double>(points.size()));
}

static std::vector<Eigen::Vector2d> outerContourByAngleBins(const std::vector<Eigen::Vector2d>& points, int bins) {
    bins = std::max(24, bins);
    const Eigen::Vector2d c = centroid2D(points);
    std::vector<double> best_radius(static_cast<std::size_t>(bins), -1.0);
    std::vector<Eigen::Vector2d> best_points(static_cast<std::size_t>(bins), Eigen::Vector2d::Zero());
    constexpr double pi = 3.14159265358979323846;

    for (const auto& p : points) {
        const Eigen::Vector2d d = p - c;
        double angle = std::atan2(d.y(), d.x());
        if (angle < 0.0) {
            angle += 2.0 * pi;
        }
        int bin = static_cast<int>(std::floor(angle / (2.0 * pi) * static_cast<double>(bins)));
        bin = std::clamp(bin, 0, bins - 1);
        const double radius = d.norm();
        if (radius > best_radius[static_cast<std::size_t>(bin)]) {
            best_radius[static_cast<std::size_t>(bin)] = radius;
            best_points[static_cast<std::size_t>(bin)] = p;
        }
    }

    std::vector<Eigen::Vector2d> contour;
    contour.reserve(static_cast<std::size_t>(bins));
    for (int i = 0; i < bins; ++i) {
        if (best_radius[static_cast<std::size_t>(i)] >= 0.0) {
            contour.push_back(best_points[static_cast<std::size_t>(i)]);
        }
    }
    return contour;
}

static std::vector<Eigen::Vector2d> smoothClosedContour(const std::vector<Eigen::Vector2d>& contour, int window) {
    if (contour.empty()) {
        return contour;
    }
    window = std::max(1, window);
    if (window % 2 == 0) {
        ++window;
    }
    const int n = static_cast<int>(contour.size());
    const int radius = window / 2;
    std::vector<Eigen::Vector2d> smoothed;
    smoothed.reserve(contour.size());
    for (int i = 0; i < n; ++i) {
        Eigen::Vector2d sum = Eigen::Vector2d::Zero();
        int count = 0;
        for (int k = -radius; k <= radius; ++k) {
            const int idx = (i + k + n) % n;
            sum += contour[static_cast<std::size_t>(idx)];
            ++count;
        }
        smoothed.push_back(sum / static_cast<double>(count));
    }
    return smoothed;
}

static std::vector<Eigen::Vector2d> resampleClosedPolyline(const std::vector<Eigen::Vector2d>& polyline, int count) {
    count = std::max(8, count);
    const int n = static_cast<int>(polyline.size());
    std::vector<double> cumulative(static_cast<std::size_t>(n + 1), 0.0);
    for (int i = 0; i < n; ++i) {
        const Eigen::Vector2d& a = polyline[static_cast<std::size_t>(i)];
        const Eigen::Vector2d& b = polyline[static_cast<std::size_t>((i + 1) % n)];
        cumulative[static_cast<std::size_t>(i + 1)] = cumulative[static_cast<std::size_t>(i)] + (b - a).norm();
    }
    const double total = cumulative.back();
    if (total <= 1e-12) {
        return polyline;
    }

    std::vector<Eigen::Vector2d> sampled;
    sampled.reserve(static_cast<std::size_t>(count));
    int segment = 0;
    for (int i = 0; i < count; ++i) {
        const double target = total * static_cast<double>(i) / static_cast<double>(count);
        while (segment + 1 < n && cumulative[static_cast<std::size_t>(segment + 1)] < target) {
            ++segment;
        }
        const double seg_start = cumulative[static_cast<std::size_t>(segment)];
        const double seg_end = cumulative[static_cast<std::size_t>(segment + 1)];
        const double alpha = seg_end > seg_start ? (target - seg_start) / (seg_end - seg_start) : 0.0;
        const Eigen::Vector2d& a = polyline[static_cast<std::size_t>(segment)];
        const Eigen::Vector2d& b = polyline[static_cast<std::size_t>((segment + 1) % n)];
        sampled.push_back(a + alpha * (b - a));
    }
    return sampled;
}

static Eigen::Vector2d closedUniformCubicNurbsPoint(const std::vector<Eigen::Vector2d>& controls, double t) {
    const int n = static_cast<int>(controls.size());
    const double scaled = t * static_cast<double>(n);
    const int i = static_cast<int>(std::floor(scaled)) % n;
    const double u = scaled - std::floor(scaled);
    const double u2 = u * u;
    const double u3 = u2 * u;

    const double b0 = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0;
    const double b1 = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
    const double b2 = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0;
    const double b3 = u3 / 6.0;

    const Eigen::Vector2d& p0 = controls[static_cast<std::size_t>((i - 1 + n) % n)];
    const Eigen::Vector2d& p1 = controls[static_cast<std::size_t>(i)];
    const Eigen::Vector2d& p2 = controls[static_cast<std::size_t>((i + 1) % n)];
    const Eigen::Vector2d& p3 = controls[static_cast<std::size_t>((i + 2) % n)];
    return b0 * p0 + b1 * p1 + b2 * p2 + b3 * p3;
}

static std::vector<Eigen::Vector2d> fitSmoothClosedNurbsCurve(
    const std::vector<Eigen::Vector2d>& boundary,
    int control_count,
    int smooth_window,
    int samples,
    std::vector<Eigen::Vector2d>& controls) {
    samples = std::max(samples, 64);
    control_count = std::max(8, std::min(control_count, static_cast<int>(boundary.size())));
    const std::vector<Eigen::Vector2d> smoothed = smoothClosedContour(boundary, smooth_window);
    controls = resampleClosedPolyline(smoothed, control_count);

    std::vector<Eigen::Vector2d> curve;
    curve.reserve(static_cast<std::size_t>(samples + 1));
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        curve.push_back(closedUniformCubicNurbsPoint(controls, t >= 1.0 ? 0.0 : t));
    }
    return curve;
}

static double curveLength2D(const std::vector<Eigen::Vector2d>& curve) {
    double length = 0.0;
    for (std::size_t i = 1; i < curve.size(); ++i) {
        length += (curve[i] - curve[i - 1]).norm();
    }
    return length;
}

static Eigen::Vector3d liftYOZToSlicePlane(
    const Eigen::Vector2d& yz,
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& normal) {
    Eigen::Vector3d p(center.x(), yz.x(), yz.y());
    if (std::abs(normal.x()) > 1e-9) {
        p.x() = center.x() - (normal.y() * (p.y() - center.y()) + normal.z() * (p.z() - center.z())) / normal.x();
    }
    return p;
}

static GirthResult computeGirth(
    const std::string& name,
    const CloudPtr& slice,
    const Eigen::Vector3d& center,
    const Eigen::Vector3d& normal,
    const Options& opt,
    std::string& error) {
    GirthResult result;
    result.name = name;
    result.slice_points = slice->size();
    result.projection = projectYOZ(slice);
    result.boundary = outerContourByAngleBins(result.projection, opt.angle_bins);
    result.boundary_points = result.boundary.size();

    if (result.boundary.size() < 8) {
        error = name + " has too few boundary points for smooth NURBS fitting";
        return result;
    }

    const std::vector<Eigen::Vector2d> curve2d = fitSmoothClosedNurbsCurve(
        result.boundary,
        opt.nurbs_control_points,
        opt.smooth_window,
        opt.curve_samples,
        result.nurbs_controls);
    result.girth = curveLength2D(curve2d);
    result.nurbs2d = curve2d;
    result.control_points = result.nurbs_controls.size();
    result.curve3d.reserve(curve2d.size());
    for (const auto& p : curve2d) {
        result.curve3d.push_back(liftYOZToSlicePlane(p, center, normal));
    }
    return result;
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

static bool saveProjectionCSV(const fs::path& path, const std::vector<Eigen::Vector2d>& points) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "index,y,z\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
        out << i << "," << points[i].x() << "," << points[i].y() << "\n";
    }
    return true;
}

static CloudPtr toCloud(const std::vector<Eigen::Vector3d>& points) {
    CloudPtr cloud(new CloudT);
    cloud->reserve(points.size());
    for (const auto& p : points) {
        cloud->push_back(toPoint(p));
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static ColorCloudPtr coloredCloud(const std::vector<Eigen::Vector3d>& points, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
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

static bool saveSampleMeasurementCSV(const fs::path& path, const std::vector<GirthResult>& results) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }
    out << "name,girth,slice_points,boundary_points,nurbs_control_points,curve_samples\n";
    for (const auto& r : results) {
        out << r.name << "," << r.girth << "," << r.slice_points << ","
            << r.boundary_points << "," << r.control_points << "," << r.curve3d.size() << "\n";
    }
    return true;
}

static bool processSample(const fs::path& sample_dir, const fs::path& out_dir, const Options& opt, std::vector<GirthResult>& results, std::string& error) {
    std::vector<Eigen::Vector3d> b;
    if (!readBKeypoints(sample_dir / "B_keypoints.csv", b, error)) {
        return false;
    }

    CloudPtr frontpart(new CloudT), middlepart(new CloudT), ass(new CloudT);
    const fs::path ann = sample_dir / "Annotations";
    if (!loadXYZFile(ann / "frontpart_1.txt", frontpart, error) ||
        !loadXYZFile(ann / "middlepart_1.txt", middlepart, error) ||
        !loadXYZFile(ann / "ass_1.txt", ass, error)) {
        return false;
    }

    const Plane front_middle = fitLinearSVMPlane(frontpart, middlepart);
    const Plane middle_ass = fitLinearSVMPlane(ass, middlepart);
    const Eigen::Vector3d b4 = b[3];
    const Eigen::Vector3d b5 = b[4];
    const Eigen::Vector3d b6 = b[5];
    const Eigen::Vector3d chest_normal = orientedNormal(front_middle.normal, b5 - b4);
    const Eigen::Vector3d hip_normal = orientedNormal(middle_ass.normal, b5 - b6);
    Eigen::Vector3d belly_normal = b6 - b4;
    if (belly_normal.norm() <= 1e-12) {
        belly_normal = b6 - b5;
    }
    belly_normal.normalize();

    CloudPtr chest_slice = sliceOneSided(mergeClouds({ frontpart, middlepart }), b4, chest_normal, opt.slice_thickness);
    CloudPtr belly_slice = sliceCentered(middlepart, b5, belly_normal, opt.slice_thickness);
    CloudPtr hip_slice = sliceOneSided(mergeClouds({ middlepart, ass }), b6, hip_normal, opt.slice_thickness);

    results.clear();
    results.push_back(computeGirth("chest_girth", chest_slice, b4, chest_normal, opt, error));
    if (!error.empty()) return false;
    results.push_back(computeGirth("belly_girth", belly_slice, b5, belly_normal, opt, error));
    if (!error.empty()) return false;
    results.push_back(computeGirth("hip_girth", hip_slice, b6, hip_normal, opt, error));
    if (!error.empty()) return false;

    const fs::path sample_out = out_dir / sample_dir.filename();
    const fs::path debug_out = sample_out / "girth_debug";
    fs::create_directories(debug_out);
    saveSampleMeasurementCSV(sample_out / "body_girth_measurement.csv", results);

    const std::vector<CloudPtr> slices = { chest_slice, belly_slice, hip_slice };
    const std::vector<Eigen::Vector3d> centers = { b4, b5, b6 };
    const std::vector<Eigen::Vector3d> normals = { chest_normal, belly_normal, hip_normal };
    for (std::size_t i = 0; i < results.size(); ++i) {
        const auto& r = results[i];
        const std::string prefix = r.name;
        pcl::io::savePCDFileASCII((debug_out / (prefix + "_slice.pcd")).string(), *slices[i]);
        saveProjectionCSV(debug_out / (prefix + "_projection_yz.csv"), r.projection);
        saveProjectionCSV(debug_out / (prefix + "_boundary_yz.csv"), r.boundary);
        saveProjectionCSV(debug_out / (prefix + "_smooth_nurbs_yz.csv"), r.nurbs2d);
        saveProjectionCSV(debug_out / (prefix + "_smooth_nurbs_controls_yz.csv"), r.nurbs_controls);
        saveXYZ(debug_out / (prefix + "_smooth_nurbs_curve.xyz"), r.curve3d);
        pcl::io::savePCDFileASCII((debug_out / (prefix + "_smooth_nurbs_curve.pcd")).string(), *toCloud(r.curve3d));
        pcl::io::savePCDFileASCII((debug_out / (prefix + "_smooth_nurbs_curve_magenta.pcd")).string(), *coloredCloud(r.curve3d, 255, 0, 255));
    }

    std::cout << "sample: " << sample_dir << std::endl;
    std::cout << "output: " << sample_out << std::endl;
    for (const auto& r : results) {
        std::cout << r.name << ": " << r.girth
                  << " (slice=" << r.slice_points << ", boundary=" << r.boundary_points
                  << ", controls=" << r.control_points << ")" << std::endl;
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
        std::cerr << "Usage: BodyGirth_Nurbs <sample_dir_or_root> [out_dir] "
                  << "[--batch] [--slice-thickness t] [--angle-bins n] "
                  << "[--nurbs-control-points n] [--smooth-window n] [--curve-samples n]\n";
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
        } else if (arg == "--slice-thickness" && i + 1 < argc) {
            opt.slice_thickness = std::stod(argv[++i]);
        } else if (arg == "--angle-bins" && i + 1 < argc) {
            opt.angle_bins = std::max(24, std::stoi(argv[++i]));
        } else if (arg == "--nurbs-control-points" && i + 1 < argc) {
            opt.nurbs_control_points = std::max(8, std::stoi(argv[++i]));
        } else if (arg == "--smooth-window" && i + 1 < argc) {
            opt.smooth_window = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--curve-samples" && i + 1 < argc) {
            opt.curve_samples = std::max(64, std::stoi(argv[++i]));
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
        std::vector<GirthResult> results;
        std::string error;
        if (!processSample(opt.input, opt.out_dir, opt, results, error)) {
            std::cerr << error << std::endl;
            return 2;
        }
        return 0;
    }

    const std::vector<fs::path> samples = readBatchSamples(opt.input);
    std::vector<std::string> failures;
    std::vector<std::pair<fs::path, std::vector<GirthResult>>> all_results;
    all_results.reserve(samples.size());

    for (std::size_t i = 0; i < samples.size(); ++i) {
        std::vector<GirthResult> results;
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
    const fs::path summary_path = opt.out_dir / "body_girth_measurements.csv";
    std::ofstream summary(summary_path);
    summary << "sample,chest_girth,belly_girth,hip_girth,chest_slice,belly_slice,hip_slice\n";
    for (const auto& [sample, results] : all_results) {
        summary << sample.filename().string();
        for (const auto& r : results) {
            summary << "," << r.girth;
        }
        for (const auto& r : results) {
            summary << "," << r.slice_points;
        }
        summary << "\n";
    }
    std::cout << "summary: " << summary_path << std::endl;

    if (!failures.empty()) {
        const fs::path failure_path = opt.out_dir / "_body_girth_failures.txt";
        std::ofstream out(failure_path);
        for (const auto& line : failures) {
            out << line << "\n";
        }
        std::cout << "failure log: " << failure_path << std::endl;
    }
    return failures.empty() ? 0 : 2;
}
