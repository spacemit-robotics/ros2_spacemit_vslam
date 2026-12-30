/**
 * @file build_localization_map.cpp
 * @brief Build the CosPlace + ALIKED database from optimized K3 video keyframes.
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <yaml-cpp/yaml.h>

#include "vio/rig_calibration.h"

namespace
{
namespace fs = std::filesystem;
namespace sl = spacemit_vslam::localization;
using Clock = std::chrono::steady_clock;

std::ifstream OpenTable(const fs::path& path, const std::string& header)
{
    std::ifstream input(path);
    std::string line;
    if (!std::getline(input, line) || line != header)
        throw std::runtime_error("Missing or incompatible table: " + path.string());
    return input;
}

// The poses are in visual_map. Applying the gravity transform here would apply it
// twice, since the navigation bridge transforms every visual localization result.
std::vector<sl::TimedPose> LoadPoses(const fs::path& path)
{
    auto input = OpenTable(path, "timestamp_ns,tx,ty,tz,qx,qy,qz,qw");
    std::vector<sl::TimedPose> poses;
    std::string line;
    while (std::getline(input, line))
    {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        sl::TimedPose pose;
        row >> pose.timestamp_ns;
        for (auto& value : pose.pose.translation_m)
            row >> value;
        for (auto& value : pose.pose.orientation_xyzw)
            row >> value;
        if (!row || !(row >> std::ws).eof())
            throw std::runtime_error("Invalid optimized pose");
        poses.push_back(pose);
    }
    return poses;
}

// MJPEG packets are independently decodable. Skip packets between retained exposures
// without seeking by FPS, which would lose the recorded sensor timestamps.
class KeyframeReader
{
public:
    KeyframeReader(const fs::path& video, const fs::path& site)
        : video_(video.string(), cv::CAP_FFMPEG, {cv::CAP_PROP_FORMAT, -1})
    {
        if (!video_.isOpened() || video_.get(cv::CAP_PROP_FORMAT) != -1)
            throw std::runtime_error("Expected an MJPEG video with raw packet access");
        const auto streams = YAML::LoadFile((site / "camera.json").string())["streams"];
        for (std::size_t eye = 0; eye < crops_.size(); ++eye)
        {
            const auto stream = streams[eye == 0 ? "left" : "right"];
            const auto crop = stream["crop"];
            crops_[eye] = cv::Rect(crop["x"].as<int>(), crop["y"].as<int>(),
                crop["width"].as<int>(), crop["height"].as<int>());
            const cv::Size size(stream["output"]["width"].as<int>(),
                stream["output"]["height"].as<int>());
            if (size.width <= 0 || size.height <= 0 || (eye && size != size_))
                throw std::runtime_error("Invalid stereo output dimensions");
            size_ = size;
        }
        auto targets = OpenTable(site / "source/targets.csv",
            "source_frame_index,image_timestamp_ns,selection");
        std::string line;
        while (std::getline(targets, line))
        {
            std::istringstream row(line);
            std::int64_t index, stamp;
            char first, second;
            std::string selection;
            if (!(row >> index >> first >> stamp >> second >> selection) ||
                first != ',' || second != ',' || selection != "valid" ||
                !indices_.emplace(stamp, index).second)
                throw std::runtime_error("Invalid or repeated keyframe exposure");
        }
    }

    cv::Size GetSize() const
    {
        return size_;
    }

    // Returned buffers remain valid until the next read, as required by the SDK.
    std::vector<sl::InputImage> Read(std::int64_t stamp)
    {
        const auto target = indices_.at(stamp);
        if (target < next_)
            throw std::runtime_error("Out-of-order video keyframe");
        while (next_ <= target)
        {
            if (!video_.grab())
                throw std::runtime_error("Video ended before the requested keyframe");
            ++next_;
        }
        cv::Mat packet;
        if (!video_.retrieve(packet))
            throw std::runtime_error("Cannot read keyframe packet");
        // K3 MP4 files may carry an mp4v sample tag despite containing JPEG packets.
        // Match the replay reader's packet checks instead of depending on that tag.
        if (packet.type() != CV_8UC1 || !packet.isContinuous() || packet.total() < 4 ||
            packet.data[0] != 0xff || packet.data[1] != 0xd8 ||
            packet.data[packet.total() - 2] != 0xff || packet.data[packet.total() - 1] != 0xd9)
            throw std::runtime_error("Expected a complete JPEG at the selected exposure");
        const auto gray =
            cv::imdecode(packet, cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
        if (gray.empty())
            throw std::runtime_error("Cannot decode selected MJPEG frame");
        std::vector<sl::InputImage> images;
        for (std::uint32_t eye = 0; eye < crops_.size(); ++eye)
        {
            cv::resize(gray(crops_[eye]), buffers_[eye], size_, 0, 0, cv::INTER_AREA);
            images.push_back({sl::InputImage::PixelFormat::kMono8, buffers_[eye].data,
                size_.width, size_.height, static_cast<int>(buffers_[eye].step), stamp, eye});
        }
        return images;
    }

private:
    cv::VideoCapture video_;
    std::map<std::int64_t, std::int64_t> indices_;
    std::int64_t next_ = 0;
    std::array<cv::Rect, 2> crops_;
    std::array<cv::Mat, 2> buffers_;
    cv::Size size_;
};
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc != 6)
            throw std::invalid_argument(
                "Expected video, site, CosPlace config, model and ALIKED manifest");
        cv::setNumThreads(1);
        const auto start = Clock::now();
        const fs::path site(argv[2]);
        const auto visual = site / "visual";
        const auto output = visual / "map.bin";
        if (fs::exists(output))
            throw std::runtime_error("A localization map already exists in the site");
        const auto poses = LoadPoses(visual / "keyframes.csv");
        KeyframeReader reader(argv[1], site);
        const auto size = reader.GetSize();
        const auto rig = vio::LoadRigCalibration(
            (site / "calibration.yaml").string(), false, size.width, size.height, 0.0F, "");
        sl::Options options;
        options.place = {argv[3], argv[4], 5};
        options.mapping.learned_feature_manifest = argv[5];
        sl::Session session(rig.rig, options);
        const auto pending = visual / ".localization";
        const auto seconds = [start]()
        {
            return std::chrono::duration<double>(Clock::now() - start).count();
        };
        std::size_t count = 0;
        const auto views = session.BuildLocalizationMap({pending.string()}, poses,
            [&](std::int64_t stamp)
            {
                if (count % 32 == 0 || count == 4)
                    std::cout << "CosPlace+ALIKED " << count << '/' << poses.size()
                        << " elapsed_s=" << seconds() << std::endl;
                ++count;
                return reader.Read(stamp);
            });
        // Atomically publish only the completed binary next to the frozen poses.
        fs::create_hard_link(pending / "map.bin", output);
        fs::remove(pending / "map.bin");
        fs::remove(pending);
        std::cout << "CosPlace+ALIKED views=" << views << " keyframes=" << poses.size()
            << " elapsed_s=" << seconds() << " saved=" << output << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Cannot build localization map: " << error.what() << std::endl;
        return 1;
    }
}
