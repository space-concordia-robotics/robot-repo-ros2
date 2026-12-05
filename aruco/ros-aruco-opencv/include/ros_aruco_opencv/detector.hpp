// Copyright 2025 Fictionlab sp. z o.o.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#pragma once

#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <ros2_fmt_logger/logger.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "ros_aruco_opencv_msgs/msg/aruco_marker.hpp"
#include "ros_aruco_opencv_msgs/msg/board_pose.hpp"

namespace ros_aruco_opencv {
    /// @brief Strategy for selecting the best pose among multiple candidates
    enum class PoseSelectorStrategy : std::uint8_t {
        /// Select pose with the lowest reprojection error
        REPROJECTION_ERROR,
        /// Select pose with the plane normal most parallel to camera view direction
        PLANE_NORMAL_PARALLEL,
    };

    /// @brief Configuration for pose selection
    struct PoseSelectorConfig {
        /// Strategy to use for pose selection
        PoseSelectorStrategy strategy = PoseSelectorStrategy::REPROJECTION_ERROR;
        /// Enable debug output
        bool debug = false;
    };

    struct DetectorParams {
        double marker_size;
        PoseSelectorConfig pose_selector;
    };

    class ArucoDetector {
    public:
        ArucoDetector() = delete;
        explicit ArucoDetector(const rclcpp::Logger& logger);

        void setDictionary(const std::string& dictionary_name);
        void setDetectorParameters(const DetectorParams& params);
        void setArucoParameters(const cv::Ptr<cv::aruco::DetectorParameters>& params);
        void setCameraIntrinsics(const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs);
        void updateCameraInfo(const sensor_msgs::msg::CameraInfo& cam_info, bool image_is_rectified);
        void getIntrinsics(cv::Mat& camera_matrix, cv::Mat& dist_coeffs) const;
        void setBoards(const std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>>& boards);
        cv::Ptr<cv::aruco::Dictionary> getDictionary();

        /**
         * @brief Detects markers in the given image
         * @param image Input image
         * @param marker_ids Output vector of detected marker IDs
         * @param marker_corners Output vector of detected marker corners
         * @param rejected_corners Output vector of rejected marker corners
         */
        void detect(
            const cv::Mat& image,
            std::vector<int>& marker_ids,
            std::vector<std::vector<cv::Point2f>>& marker_corners,
            std::vector<std::vector<cv::Point2f>>& rejected_corners
        ) const;

        /**
         * @brief Estimates poses of detected markers
         * @param marker_ids IDs of detected markers
         * @param marker_corners Corners of detected markers
         * @param marker_poses Output vector of estimated marker poses
         * @param rotations Output rotation vectors of estimated poses
         * @param translations Output translation vectors of estimated poses
         */
        void estimateMarkerPoses(
            const std::vector<int>& marker_ids,
            const std::vector<std::vector<cv::Point2f>>& marker_corners,
            std::vector<ros_aruco_opencv_msgs::msg::ArucoMarker>& marker_poses,
            std::vector<cv::Vec3d>& rotations,
            std::vector<cv::Vec3d>& translations
        ) const;

        /**
         * @brief Estimates poses of known boards from detected markers
         * @param marker_ids IDs of detected markers
         * @param marker_corners Corners of detected markers
         * @param board_poses Output vector of estimated board poses
         * @param rotations Output rotation vectors of estimated board poses
         * @param translations Output translation vectors of estimated board poses
         */
        void estimateBoardPoses(
            const std::vector<int>& marker_ids,
            const std::vector<std::vector<cv::Point2f>>& marker_corners,
            std::vector<ros_aruco_opencv_msgs::msg::BoardPose>& board_poses,
            std::vector<cv::Vec3d>& rotations,
            std::vector<cv::Vec3d>& translations
        ) const;

    private:
        /**
         * @brief Updates the 3D object points of the marker corners based on the marker size
         */
        void updateMarkerObjectPoints(double marker_size);

        /**
         * @brief Selects the best pose from multiple candidates based on the given strategy
         * @param rotations Rotation vectors of candidate poses
         * @param translations Translation vectors of candidate poses
         * @param reproj_errors Reprojection errors of candidate poses
         * @param selector_config Configuration for pose selection
         * @return Index of the selected pose. Returns -1 if no valid pose is found.
         */
        ssize_t selectPoseFromCandidates(
            const std::vector<cv::Vec3d>& rotations,
            const std::vector<cv::Vec3d>& translations,
            const std::vector<double>& reproj_errors,
            const PoseSelectorConfig& selector_config
        ) const;

        ros2_fmt_logger::Logger logger;

        cv::Ptr<cv::aruco::Dictionary> dictionary;
        cv::Ptr<cv::aruco::DetectorParameters> aruco_parameters;
        cv::Mat camera_matrix;
        cv::Mat distortion_coeffs;
        cv::Mat marker_obj_points;
        std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>> boards;

        DetectorParams params{};

        mutable std::mutex intrinsics_mutex;
    };
}
