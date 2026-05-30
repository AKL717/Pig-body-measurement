#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <pcl/common/centroid.h>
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
    fs::path sample_dir;
    fs::path out_dir;
    bool out_dir_set = false;
    bool batch = false;
    bool global_align = true;
    float ear_cluster_radius = 0.025f;
    float slice_thickness = 0.04f;
    std::size_t candidate_count = 10;
    bool use_max_z = true;
};

struct Parts {
    CloudPtr head{ new CloudT };
    CloudPtr frontpart{ new CloudT };
    CloudPtr middlepart{ new CloudT };
    CloudPtr ass{ new CloudT };
    CloudPtr tail{ new CloudT };
    CloudPtr leftear{ new CloudT };
    CloudPtr rightear{ new CloudT };
};

struct Plane {
    Eigen::Vector3f normal = Eigen::Vector3f::UnitX();
    float bias = 0.0f;
};

struct GlobalTransform {
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();

    Eigen::Vector3f apply(const Eigen::Vector3f& p) const {
        return rotation * (p - center);
    }

    Eigen::Vector3f inverse(const Eigen::Vector3f& p) const {
        return rotation.transpose() * p + center;
    }
};

static Eigen::Vector3f toEigen(const PointT& p) {
    return Eigen::Vector3f(p.x, p.y, p.z);
}

static PointT toPoint(const Eigen::Vector3f& v) {
    return PointT(v.x(), v.y(), v.z());
}

static bool loadXYZFile(const fs::path& filename, CloudPtr cloud) {
    std::ifstream infile(filename);
    if (!infile.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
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
    return true;
}

static bool saveXYZFile(const fs::path& filename, const CloudPtr& cloud) {
    fs::create_directories(filename.parent_path());
    std::ofstream out(filename);
    if (!out.is_open()) {
        std::cerr << "Failed to write file: " << filename << std::endl;
        return false;
    }
    for (const auto& p : cloud->points) {
        out << p.x << " " << p.y << " " << p.z << "\n";
    }
    return true;
}

static void saveRedKeypointsPCD(const fs::path& filename, const std::vector<std::pair<std::string, PointT>>& keypoints) {
    fs::create_directories(filename.parent_path());
    ColorCloudPtr cloud(new ColorCloudT);
    for (const auto& [_, p] : keypoints) {
        ColorPointT q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        q.r = 255;
        q.g = 0;
        q.b = 0;
        cloud->push_back(q);
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    pcl::io::savePCDFileASCII(filename.string(), *cloud);
}

static Eigen::Vector3f centroid(const CloudPtr& cloud) {
    Eigen::Vector4f c4;
    pcl::compute3DCentroid(*cloud, c4);
    return c4.head<3>();
}

static Eigen::Vector3f centroid(const std::vector<Eigen::Vector3f>& points) {
    Eigen::Vector3f c = Eigen::Vector3f::Zero();
    for (const auto& p : points) {
        c += p;
    }
    return points.empty() ? c : c / static_cast<float>(points.size());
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

static void transformCloud(CloudPtr cloud, const GlobalTransform& transform) {
    for (auto& p : cloud->points) {
        p = toPoint(transform.apply(toEigen(p)));
    }
}

static void inverseTransformCloud(CloudPtr cloud, const GlobalTransform& transform) {
    for (auto& p : cloud->points) {
        p = toPoint(transform.inverse(toEigen(p)));
    }
}

static PointT inverseTransformPoint(const PointT& point, const GlobalTransform& transform) {
    return toPoint(transform.inverse(toEigen(point)));
}

static Eigen::Matrix3f rotationAroundZ(float angle) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    Eigen::Matrix3f r = Eigen::Matrix3f::Identity();
    r(0, 0) = c;
    r(0, 1) = -s;
    r(1, 0) = s;
    r(1, 1) = c;
    return r;
}

static GlobalTransform alignHeadToPositiveX(Parts& parts) {
    CloudPtr body = mergeClouds({ parts.head, parts.frontpart, parts.middlepart, parts.ass, parts.tail });
    const Eigen::Vector3f body_center = centroid(body);
    CloudPtr head_side = mergeClouds({ parts.head, parts.leftear, parts.rightear });

    Eigen::Vector3f direction = centroid(head_side) - centroid(parts.tail);
    direction.z() = 0.0f;
    if (direction.norm() < 1e-6f) {
        direction = centroid(parts.head) - centroid(parts.ass);
        direction.z() = 0.0f;
    }
    const float angle = -std::atan2(direction.y(), direction.x());
    const Eigen::Matrix3f rotation = rotationAroundZ(angle);

    GlobalTransform transform;
    transform.center = body_center;
    transform.rotation = rotation;

    transformCloud(parts.head, transform);
    transformCloud(parts.frontpart, transform);
    transformCloud(parts.middlepart, transform);
    transformCloud(parts.ass, transform);
    transformCloud(parts.tail, transform);
    transformCloud(parts.leftear, transform);
    transformCloud(parts.rightear, transform);
    return transform;
}

static bool loadParts(const fs::path& sample_dir, Parts& parts) {
    const fs::path ann = sample_dir / "Annotations";
    const std::vector<std::pair<std::string, CloudPtr>> files = {
        { "head_1.txt", parts.head },
        { "frontpart_1.txt", parts.frontpart },
        { "middlepart_1.txt", parts.middlepart },
        { "ass_1.txt", parts.ass },
        { "tail_1.txt", parts.tail },
        { "leftear_1.txt", parts.leftear },
        { "rightear_1.txt", parts.rightear },
    };
    for (const auto& [name, cloud] : files) {
        const fs::path path = ann / name;
        if (!loadXYZFile(path, cloud)) {
            return false;
        }
    }
    return true;
}

static float percentile(std::vector<float> values, float pct) {
    if (values.empty()) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    pct = std::clamp(pct, 0.0f, 100.0f);
    const float idx = (pct / 100.0f) * static_cast<float>(values.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(idx));
    const std::size_t hi = static_cast<std::size_t>(std::ceil(idx));
    std::nth_element(values.begin(), values.begin() + lo, values.end());
    const float vlo = values[lo];
    if (hi == lo) {
        return vlo;
    }
    std::nth_element(values.begin(), values.begin() + hi, values.end());
    const float vhi = values[hi];
    return vlo + (vhi - vlo) * (idx - static_cast<float>(lo));
}

static float robustMid(const CloudPtr& cloud, char axis) {
    std::vector<float> values;
    values.reserve(cloud->size());
    for (const auto& p : cloud->points) {
        if (axis == 'x') values.push_back(p.x);
        if (axis == 'y') values.push_back(p.y);
        if (axis == 'z') values.push_back(p.z);
    }
    const float lo = percentile(values, 2.0f);
    const float hi = percentile(values, 98.0f);
    return 0.5f * (lo + hi);
}

static float zExtreme(const CloudPtr& cloud, bool use_max_z) {
    std::vector<float> z;
    z.reserve(cloud->size());
    for (const auto& p : cloud->points) {
        z.push_back(p.z);
    }
    return use_max_z ? percentile(z, 99.0f) : percentile(z, 1.0f);
}

static PointT nearestPointToTarget(const CloudPtr& cloud, const Eigen::Vector3f& target, const Eigen::Vector3f& weights = Eigen::Vector3f::Ones()) {
    float best = std::numeric_limits<float>::infinity();
    PointT best_point = cloud->points.front();
    for (const auto& p : cloud->points) {
        const Eigen::Vector3f diff = (toEigen(p) - target).cwiseProduct(weights);
        const float score = diff.squaredNorm();
        if (score < best) {
            best = score;
            best_point = p;
        }
    }
    return best_point;
}

static PointT centroidOfBestTargetMatches(
    const CloudPtr& cloud,
    const Eigen::Vector3f& target,
    const Eigen::Vector3f& weights,
    std::size_t candidate_count) {
    std::vector<std::pair<float, std::size_t>> ranked;
    ranked.reserve(cloud->size());
    for (std::size_t i = 0; i < cloud->size(); ++i) {
        const Eigen::Vector3f diff = (toEigen(cloud->points[i]) - target).cwiseProduct(weights);
        ranked.emplace_back(diff.squaredNorm(), i);
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

    std::vector<Eigen::Vector3f> selected;
    selected.reserve(std::min(candidate_count, ranked.size()));
    const std::size_t take = std::min(candidate_count, ranked.size());
    for (std::size_t i = 0; i < take; ++i) {
        selected.push_back(toEigen(cloud->points[ranked[i].second]));
    }
    return toPoint(centroid(selected));
}

static CloudPtr clusterNearAnchor(const CloudPtr& cloud, const PointT& anchor, float radius, std::size_t min_points = 20) {
    CloudPtr cluster(new CloudT);
    float current = radius;
    while (cluster->size() < min_points && current <= radius * 8.0f) {
        cluster->clear();
        for (const auto& p : cloud->points) {
            const float d = (toEigen(p) - toEigen(anchor)).norm();
            if (d <= current) {
                cluster->push_back(p);
            }
        }
        current *= 1.5f;
    }
    if (cluster->empty()) {
        std::vector<std::pair<float, PointT>> ranked;
        ranked.reserve(cloud->size());
        for (const auto& p : cloud->points) {
            ranked.emplace_back((toEigen(p) - toEigen(anchor)).norm(), p);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (std::size_t i = 0; i < std::min(min_points, ranked.size()); ++i) {
            cluster->push_back(ranked[i].second);
        }
    }
    cluster->width = static_cast<std::uint32_t>(cluster->size());
    cluster->height = 1;
    cluster->is_dense = true;
    return cluster;
}

static PointT minXPoint(const CloudPtr& cloud) {
    return *std::min_element(cloud->points.begin(), cloud->points.end(),
        [](const PointT& a, const PointT& b) { return a.x < b.x; });
}

static bool minXPointIndex(const CloudPtr& cloud, const std::vector<char>& removed, std::size_t& index) {
    float best = std::numeric_limits<float>::infinity();
    bool found = false;
    for (std::size_t i = 0; i < cloud->size(); ++i) {
        if (removed[i]) {
            continue;
        }
        if (!found || cloud->points[i].x < best) {
            best = cloud->points[i].x;
            index = i;
            found = true;
        }
    }
    return found;
}

static PointT computeB1(
    const CloudPtr& left_ear,
    const CloudPtr& right_ear,
    float radius,
    std::size_t candidate_count,
    CloudPtr& left_cluster,
    CloudPtr& right_cluster) {
    left_cluster.reset(new CloudT);
    right_cluster.reset(new CloudT);
    std::vector<char> left_removed(left_ear->size(), 0);
    std::vector<char> right_removed(right_ear->size(), 0);
    std::vector<Eigen::Vector3f> candidates;
    candidates.reserve(candidate_count);

    for (std::size_t i = 0; i < candidate_count; ++i) {
        std::size_t left_index = 0;
        std::size_t right_index = 0;
        if (!minXPointIndex(left_ear, left_removed, left_index) ||
            !minXPointIndex(right_ear, right_removed, right_index)) {
            break;
        }

        CloudPtr left_near = clusterNearAnchor(left_ear, left_ear->points[left_index], radius);
        CloudPtr right_near = clusterNearAnchor(right_ear, right_ear->points[right_index], radius);
        candidates.push_back(0.5f * (centroid(left_near) + centroid(right_near)));
        *left_cluster += *left_near;
        *right_cluster += *right_near;
        left_removed[left_index] = 1;
        right_removed[right_index] = 1;
    }

    left_cluster->width = static_cast<std::uint32_t>(left_cluster->size());
    left_cluster->height = 1;
    left_cluster->is_dense = true;
    right_cluster->width = static_cast<std::uint32_t>(right_cluster->size());
    right_cluster->height = 1;
    right_cluster->is_dense = true;

    if (candidates.empty()) {
        CloudPtr left_near = clusterNearAnchor(left_ear, minXPoint(left_ear), radius);
        CloudPtr right_near = clusterNearAnchor(right_ear, minXPoint(right_ear), radius);
        return toPoint(0.5f * (centroid(left_near) + centroid(right_near)));
    }
    return toPoint(centroid(candidates));
}

static void sampleCloud(const CloudPtr& cloud, std::size_t max_points, std::vector<Eigen::Vector3f>& out, std::mt19937& rng) {
    out.clear();
    if (cloud->size() <= max_points) {
        out.reserve(cloud->size());
        for (const auto& p : cloud->points) out.push_back(toEigen(p));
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
    std::vector<Eigen::Vector3f> neg, pos;
    sampleCloud(negative_cloud, 6000, neg, rng);
    sampleCloud(positive_cloud, 6000, pos, rng);

    const std::size_t n = neg.size() + pos.size();
    Eigen::MatrixXf x(n, 3);
    Eigen::VectorXf y(n);
    for (std::size_t i = 0; i < neg.size(); ++i) {
        x.row(i) = neg[i].transpose();
        y(static_cast<Eigen::Index>(i)) = -1.0f;
    }
    for (std::size_t i = 0; i < pos.size(); ++i) {
        x.row(static_cast<Eigen::Index>(neg.size() + i)) = pos[i].transpose();
        y(static_cast<Eigen::Index>(neg.size() + i)) = 1.0f;
    }

    Eigen::RowVector3f mean = x.colwise().mean();
    Eigen::RowVector3f stddev;
    for (int c = 0; c < 3; ++c) {
        const Eigen::ArrayXf diff = x.col(c).array() - mean(c);
        stddev(c) = std::sqrt((diff * diff).mean()) + 1e-6f;
        x.col(c) = (x.col(c).array() - mean(c)) / stddev(c);
    }

    Eigen::Vector3f pos_mean = Eigen::Vector3f::Zero();
    Eigen::Vector3f neg_mean = Eigen::Vector3f::Zero();
    for (std::size_t i = 0; i < n; ++i) {
        if (y(static_cast<Eigen::Index>(i)) > 0) {
            pos_mean += x.row(static_cast<Eigen::Index>(i)).transpose();
        } else {
            neg_mean += x.row(static_cast<Eigen::Index>(i)).transpose();
        }
    }
    pos_mean /= static_cast<float>(pos.size());
    neg_mean /= static_cast<float>(neg.size());

    Eigen::Vector3f w = pos_mean - neg_mean;
    float b = -0.5f * w.dot(pos_mean + neg_mean);
    const float l2 = 0.01f;
    const float lr0 = 0.04f;

    for (int iter = 0; iter < 1200; ++iter) {
        Eigen::Vector3f grad_w = l2 * w;
        float grad_b = 0.0f;
        int active_count = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const Eigen::Vector3f xi = x.row(static_cast<Eigen::Index>(i)).transpose();
            const float yi = y(static_cast<Eigen::Index>(i));
            const float margin = yi * (w.dot(xi) + b);
            if (margin < 1.0f) {
                grad_w -= yi * xi;
                grad_b -= yi;
                ++active_count;
            }
        }
        if (active_count > 0) {
            grad_w /= static_cast<float>(active_count);
            grad_b /= static_cast<float>(active_count);
        }
        const float lr = lr0 / std::sqrt(1.0f + 0.01f * static_cast<float>(iter));
        w -= lr * grad_w;
        b -= lr * grad_b;
    }

    Eigen::Vector3f w_orig;
    w_orig.x() = w.x() / stddev(0);
    w_orig.y() = w.y() / stddev(1);
    w_orig.z() = w.z() / stddev(2);
    float b_orig = b - w.x() * mean(0) / stddev(0) - w.y() * mean(1) / stddev(1) - w.z() * mean(2) / stddev(2);

    const float norm = w_orig.norm() + 1e-8f;
    Plane plane;
    plane.normal = w_orig / norm;
    plane.bias = b_orig / norm;
    return plane;
}

static CloudPtr sliceByPlane(const CloudPtr& cloud, const Plane& plane, float thickness, std::size_t min_points = 80) {
    CloudPtr sliced(new CloudT);
    float current = thickness;
    while (sliced->size() < min_points && current <= thickness * 8.0f) {
        sliced->clear();
        const float half = 0.5f * current;
        for (const auto& p : cloud->points) {
            const float d = plane.normal.dot(toEigen(p)) + plane.bias;
            if (std::fabs(d) <= half) {
                sliced->push_back(p);
            }
        }
        current *= 1.5f;
    }
    if (sliced->empty()) {
        std::vector<std::pair<float, PointT>> ranked;
        ranked.reserve(cloud->size());
        for (const auto& p : cloud->points) {
            ranked.emplace_back(std::fabs(plane.normal.dot(toEigen(p)) + plane.bias), p);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (std::size_t i = 0; i < std::min(min_points, ranked.size()); ++i) {
            sliced->push_back(ranked[i].second);
        }
    }
    sliced->width = static_cast<std::uint32_t>(sliced->size());
    sliced->height = 1;
    sliced->is_dense = true;
    return sliced;
}

static PointT keypointFromYOZSection(const CloudPtr& section, bool use_max_z, std::size_t candidate_count) {
    Eigen::Vector3f target;
    target.x() = robustMid(section, 'x');
    target.y() = robustMid(section, 'y');
    target.z() = zExtreme(section, use_max_z);
    return centroidOfBestTargetMatches(section, target, Eigen::Vector3f(0.75f, 1.0f, 1.35f), candidate_count);
}

static Eigen::Matrix3f localXYPCARotation(const CloudPtr& cloud) {
    Eigen::Matrix2f cov = Eigen::Matrix2f::Zero();
    const Eigen::Vector3f c = centroid(cloud);
    for (const auto& p : cloud->points) {
        Eigen::Vector2f q(p.x - c.x(), p.y - c.y());
        cov += q * q.transpose();
    }
    cov /= std::max(1.0f, static_cast<float>(cloud->size() - 1));
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(cov);
    Eigen::Vector2f axis = solver.eigenvectors().col(1);
    if (axis.x() < 0.0f) axis = -axis;
    return rotationAroundZ(-std::atan2(axis.y(), axis.x()));
}

static PointT pcaMidpointKeypoint(const CloudPtr& cloud, bool use_max_z, std::size_t candidate_count) {
    const Eigen::Vector3f c = centroid(cloud);
    const Eigen::Matrix3f rot = localXYPCARotation(cloud);
    CloudPtr local(new CloudT);
    local->points.reserve(cloud->size());
    for (const auto& p : cloud->points) {
        local->push_back(toPoint(rot * (toEigen(p) - c)));
    }
    Eigen::Vector3f local_key;
    local_key.x() = robustMid(local, 'x');
    local_key.y() = robustMid(local, 'y');
    local_key.z() = zExtreme(local, use_max_z);
    const Eigen::Vector3f world_target = rot.transpose() * local_key + c;
    return centroidOfBestTargetMatches(cloud, world_target, Eigen::Vector3f(0.75f, 1.0f, 1.35f), candidate_count);
}

static PointT tailRootB8(const CloudPtr& tail, std::size_t candidate_count, CloudPtr& tail_root_candidates) {
    std::vector<std::pair<float, std::size_t>> ranked;
    ranked.reserve(tail->size());
    for (std::size_t i = 0; i < tail->size(); ++i) {
        ranked.emplace_back(tail->points[i].x, i);
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first > b.first; });

    std::vector<Eigen::Vector3f> selected;
    selected.reserve(std::min(candidate_count, ranked.size()));
    const std::size_t take = std::min(candidate_count, ranked.size());
    tail_root_candidates.reset(new CloudT);
    tail_root_candidates->points.reserve(take);
    for (std::size_t i = 0; i < take; ++i) {
        const PointT& p = tail->points[ranked[i].second];
        selected.push_back(toEigen(p));
        tail_root_candidates->push_back(p);
    }
    tail_root_candidates->width = static_cast<std::uint32_t>(tail_root_candidates->size());
    tail_root_candidates->height = 1;
    tail_root_candidates->is_dense = true;
    return toPoint(centroid(selected));
}

static void writeKeypointsCSV(const fs::path& path, const std::vector<std::pair<std::string, PointT>>& keypoints) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    out << "name,x,y,z\n";
    for (const auto& [name, p] : keypoints) {
        out << name << "," << p.x << "," << p.y << "," << p.z << "\n";
    }
}

static CloudPtr keypointsToCloud(const std::vector<std::pair<std::string, PointT>>& keypoints) {
    CloudPtr cloud(new CloudT);
    for (const auto& kv : keypoints) {
        cloud->push_back(kv.second);
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

static bool processSample(const fs::path& sample_dir, const fs::path& out_dir, const Options& opt, std::string& error) {
    Parts parts;
    if (!loadParts(sample_dir, parts)) {
        error = "failed to load required part files";
        return false;
    }

    GlobalTransform transform;
    if (opt.global_align) {
        transform = alignHeadToPositiveX(parts);
    }

    CloudPtr b1_left_cluster(new CloudT), b1_right_cluster(new CloudT);
    PointT B1 = computeB1(parts.leftear, parts.rightear, opt.ear_cluster_radius, opt.candidate_count, b1_left_cluster, b1_right_cluster);

    const Plane head_front_plane = fitLinearSVMPlane(parts.head, parts.frontpart);
    CloudPtr b2_slice = sliceByPlane(parts.frontpart, head_front_plane, opt.slice_thickness);
    PointT B2 = keypointFromYOZSection(b2_slice, opt.use_max_z, opt.candidate_count);

    PointT B3 = pcaMidpointKeypoint(parts.frontpart, opt.use_max_z, opt.candidate_count);

    const Plane front_middle_plane = fitLinearSVMPlane(parts.frontpart, parts.middlepart);
    CloudPtr b4_slice = sliceByPlane(parts.middlepart, front_middle_plane, opt.slice_thickness);
    PointT B4 = keypointFromYOZSection(b4_slice, opt.use_max_z, opt.candidate_count);

    PointT B5 = pcaMidpointKeypoint(parts.middlepart, opt.use_max_z, opt.candidate_count);

    const Plane ass_middle_plane = fitLinearSVMPlane(parts.ass, parts.middlepart);
    CloudPtr b6_slice = sliceByPlane(parts.middlepart, ass_middle_plane, opt.slice_thickness);
    PointT B6 = keypointFromYOZSection(b6_slice, opt.use_max_z, opt.candidate_count);

    PointT B7 = pcaMidpointKeypoint(parts.ass, opt.use_max_z, opt.candidate_count);
    CloudPtr b8_tail_root_candidates(new CloudT);
    PointT B8 = tailRootB8(parts.tail, opt.candidate_count, b8_tail_root_candidates);

    if (opt.global_align) {
        B1 = inverseTransformPoint(B1, transform);
        B2 = inverseTransformPoint(B2, transform);
        B3 = inverseTransformPoint(B3, transform);
        B4 = inverseTransformPoint(B4, transform);
        B5 = inverseTransformPoint(B5, transform);
        B6 = inverseTransformPoint(B6, transform);
        B7 = inverseTransformPoint(B7, transform);
        B8 = inverseTransformPoint(B8, transform);
        inverseTransformCloud(b1_left_cluster, transform);
        inverseTransformCloud(b1_right_cluster, transform);
        inverseTransformCloud(b2_slice, transform);
        inverseTransformCloud(b4_slice, transform);
        inverseTransformCloud(b6_slice, transform);
        inverseTransformCloud(b8_tail_root_candidates, transform);
    }

    const std::vector<std::pair<std::string, PointT>> keypoints = {
        { "B1", B1 }, { "B2", B2 }, { "B3", B3 }, { "B4", B4 },
        { "B5", B5 }, { "B6", B6 }, { "B7", B7 }, { "B8", B8 },
    };

    const fs::path sample_out = out_dir / sample_dir.filename();
    const fs::path debug_out = sample_out / "debug";
    fs::create_directories(debug_out);

    writeKeypointsCSV(sample_out / "B_keypoints.csv", keypoints);
    CloudPtr keypoint_cloud = keypointsToCloud(keypoints);
    saveXYZFile(sample_out / "B_keypoints.xyz", keypoint_cloud);
    pcl::io::savePCDFileASCII((sample_out / "B_keypoints.pcd").string(), *keypoint_cloud);
    saveRedKeypointsPCD(sample_out / "B_keypoints_red.pcd", keypoints);

    saveXYZFile(debug_out / "B1_left_ear_cluster.xyz", b1_left_cluster);
    saveXYZFile(debug_out / "B1_right_ear_cluster.xyz", b1_right_cluster);
    saveXYZFile(debug_out / "B2_frontpart_slice.xyz", b2_slice);
    saveXYZFile(debug_out / "B4_middlepart_slice.xyz", b4_slice);
    saveXYZFile(debug_out / "B6_middlepart_reverse_slice.xyz", b6_slice);
    saveXYZFile(debug_out / "B8_tail_root_candidates.xyz", b8_tail_root_candidates);
    pcl::io::savePCDFileASCII((debug_out / "B1_left_ear_cluster.pcd").string(), *b1_left_cluster);
    pcl::io::savePCDFileASCII((debug_out / "B1_right_ear_cluster.pcd").string(), *b1_right_cluster);
    pcl::io::savePCDFileASCII((debug_out / "B2_frontpart_slice.pcd").string(), *b2_slice);
    pcl::io::savePCDFileASCII((debug_out / "B4_middlepart_slice.pcd").string(), *b4_slice);
    pcl::io::savePCDFileASCII((debug_out / "B6_middlepart_reverse_slice.pcd").string(), *b6_slice);
    pcl::io::savePCDFileASCII((debug_out / "B8_tail_root_candidates.pcd").string(), *b8_tail_root_candidates);

    std::cout << "sample: " << sample_dir << std::endl;
    std::cout << "output: " << sample_out << std::endl;
    for (const auto& [name, p] : keypoints) {
        std::cout << name << ": " << p.x << ", " << p.y << ", " << p.z << std::endl;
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
        if (entry.is_directory()) {
            samples.push_back(entry.path());
        }
    }
    std::sort(samples.begin(), samples.end());
    return samples;
}

static Options parseArgs(int argc, char** argv) {
    Options opt;
    if (argc < 2) {
        std::cerr << "Usage: BKeypoints_B1_B8 <sample_dir_or_root> [out_dir] "
                  << "[--batch] [--no-align] [--ear-radius r] [--slice-thickness t] "
                  << "[--candidate-count n] [--z-extreme max|min]\n";
        std::exit(1);
    }
    opt.sample_dir = argv[1];
    if (argc >= 3 && std::string(argv[2]).rfind("--", 0) != 0) {
        opt.out_dir = argv[2];
        opt.out_dir_set = true;
    }
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--no-align") {
            opt.global_align = false;
        } else if (arg == "--batch") {
            opt.batch = true;
        } else if (arg == "--ear-radius" && i + 1 < argc) {
            opt.ear_cluster_radius = std::stof(argv[++i]);
        } else if (arg == "--slice-thickness" && i + 1 < argc) {
            opt.slice_thickness = std::stof(argv[++i]);
        } else if (arg == "--candidate-count" && i + 1 < argc) {
            opt.candidate_count = std::max<std::size_t>(1, static_cast<std::size_t>(std::stoul(argv[++i])));
        } else if (arg == "--z-extreme" && i + 1 < argc) {
            const std::string value = argv[++i];
            opt.use_max_z = value != "min";
        }
    }
    if (!opt.out_dir_set) {
        opt.out_dir = opt.batch ? opt.sample_dir : opt.sample_dir.parent_path();
    }
    return opt;
}

int main(int argc, char** argv) {
    const Options opt = parseArgs(argc, argv);
    if (!opt.batch) {
        std::string error;
        return processSample(opt.sample_dir, opt.out_dir, opt, error) ? 0 : -1;
    }

    const std::vector<fs::path> samples = readBatchSamples(opt.sample_dir);
    std::vector<std::string> failures;
    int ok = 0;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        std::string error;
        if (processSample(samples[i], opt.out_dir, opt, error)) {
            ++ok;
        } else {
            failures.push_back(samples[i].string() + ": " + error);
        }
        if ((i + 1) % 20 == 0 || i + 1 == samples.size()) {
            std::cout << "processed " << (i + 1) << "/" << samples.size()
                      << ", ok=" << ok << ", failures=" << failures.size() << std::endl;
        }
    }

    const fs::path failure_log = opt.out_dir / "_cpp_keypoint_failures.txt";
    if (!failures.empty()) {
        std::ofstream out(failure_log);
        for (const auto& line : failures) {
            out << line << "\n";
        }
        std::cout << "failure log: " << failure_log << std::endl;
    }
    return failures.empty() ? 0 : 2;
}
