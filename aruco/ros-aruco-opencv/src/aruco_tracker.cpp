// Copyright 2022-2025 Fictionlab sp. z o.o.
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

#include <ranges>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/camera_common.hpp>
#include <magic_enum/magic_enum.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "ros_aruco_opencv/aruco_tracker_parameters.hpp"
#include "ros_aruco_opencv/board_loader.hpp"
#include "ros_aruco_opencv/detector.hpp"
#include "ros_aruco_opencv/utils.hpp"
#include "ros_aruco_opencv_msgs/msg/aruco_detections.hpp"

// using rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace ros_aruco_opencv {
    namespace {
        class ArucoTracker : public rclcpp_lifecycle::LifecycleNode {
            ros2_fmt_logger::Logger logger;

            // Parameters
            ParamListener param_listener;
            Params params;
            DetectorParams detector_params = {};
            std::shared_ptr<cv::aruco::DetectorParameters> aruco_parameters;
            bool transform_poses = false;

            // ROS
            rclcpp_lifecycle::LifecyclePublisher<ros_aruco_opencv_msgs::msg::ArucoDetections>::SharedPtr detection_pub;
            rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr debug_pub;
            rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub;
            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub;
            rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_img_sub;
            rclcpp::Time last_msg_stamp;
            bool cam_info_retrieved = false;
            rclcpp::Time callback_start_time;

            // Aruco
            std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>> boards;
            std::unique_ptr<ArucoDetector> detector;

            // Tf2
            std::shared_ptr<tf2_ros::Buffer> tf_buffer;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener;
            std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

        public:
            explicit ArucoTracker(const rclcpp::NodeOptions& options)
                : LifecycleNode("aruco_tracker", options), logger(get_logger()), param_listener(this) {}

            CallbackReturn on_configure(const rclcpp_lifecycle::State& /*previous_state*/) override {
                logger.info("Configuring");

                #if CV_VERSION_MAJOR > 4 || CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
                aruco_parameters = cv::makePtr<cv::aruco::DetectorParameters>();
                #else
                aruco_parameters = cv::aruco::DetectorParameters::create();
                #endif

                retrieveParameters();

                if (!ARUCO_DICT_MAP.contains(params.marker_dict)) {
                    logger.error("Unsupported dictionary name: {}", params.marker_dict);
                    return CallbackReturn::FAILURE;
                }

                detector = std::make_unique<ArucoDetector>(get_logger().get_child("ArucoDetector"));
                detector->setDictionary(params.marker_dict);
                detector->setDetectorParameters(detector_params);
                detector->setArucoParameters(aruco_parameters);

                if (!params.board_descriptions_path.empty()) {
                    loadBoards();
                }
                detector->setBoards(boards);

                if (params.publish_tf) {
                    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
                }

                detection_pub = create_publisher<ros_aruco_opencv_msgs::msg::ArucoDetections>("aruco_detections", 5);
                debug_pub = create_publisher<sensor_msgs::msg::Image>("~/debug", 5);

                return CallbackReturn::SUCCESS;
            }

            CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override {
                logger.info("Activating");

                if (transform_poses) {
                    tf_buffer = std::make_shared<tf2_ros::Buffer>(get_clock());
                    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
                }

                LifecycleNode::on_activate(state);

                detection_pub->on_activate();
                debug_pub->on_activate();

                param_listener.setUserCallback([this](auto new_params) {
                    params = std::move(new_params);

                    updateDetectorParams();
                    updateArucoParams();

                    detector->setDetectorParameters(detector_params);
                    detector->setArucoParameters(aruco_parameters);
                });

                logger.info("Waiting for first camera info...");

                cam_info_retrieved = false;

                const std::string image_topic = rclcpp::expand_topic_or_service_name(params.cam_base_topic, this->get_name(), this->get_namespace());
                const std::string cam_info_topic = image_transport::getCameraInfoTopic(image_topic);

                cam_info_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
                    cam_info_topic, 1,
                    [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr& cam_info) {
                        callbackCameraInfo(cam_info);
                    }
                );

                rmw_qos_profile_t image_sub_qos = rmw_qos_profile_default;
                image_sub_qos.reliability = static_cast<rmw_qos_reliability_policy_t>(params.image_sub_qos.reliability);
                image_sub_qos.durability = static_cast<rmw_qos_durability_policy_t>(params.image_sub_qos.durability);
                image_sub_qos.depth = params.image_sub_qos.depth;

                const auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(image_sub_qos), image_sub_qos);

                if (params.image_sub_compressed) {
                    compressed_img_sub = create_subscription<sensor_msgs::msg::CompressedImage>(
                        fmt::format("{}/{}", image_topic, "compressed"), qos,
                        [this](const sensor_msgs::msg::CompressedImage::ConstSharedPtr& img_msg) {
                            callbackCompressedImage(img_msg);
                        }
                    );
                } else {
                    img_sub = create_subscription<sensor_msgs::msg::Image>(
                        image_topic, qos,
                        [this](const sensor_msgs::msg::Image::ConstSharedPtr& img_msg) {
                            callbackImage(img_msg);
                        }
                    );
                }

                return CallbackReturn::SUCCESS;
            }

            CallbackReturn on_deactivate(const rclcpp_lifecycle::State& /*state*/) override {
                logger.info("Deactivating");

                cam_info_sub.reset();
                img_sub.reset();
                compressed_img_sub.reset();
                tf_listener.reset();
                tf_buffer.reset();

                detection_pub->on_deactivate();
                debug_pub->on_deactivate();

                return CallbackReturn::SUCCESS;
            }

            CallbackReturn on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/) override {
                logger.info("Cleaning up");

                tf_broadcaster.reset();
                aruco_parameters.reset();
                detector.reset();
                detection_pub.reset();
                debug_pub.reset();
                boards.clear();

                return CallbackReturn::SUCCESS;
            }

            CallbackReturn on_shutdown(const rclcpp_lifecycle::State& /*state*/) override {
                logger.info("Shutting down");

                cam_info_sub.reset();
                img_sub.reset();
                compressed_img_sub.reset();
                tf_listener.reset();
                tf_buffer.reset();
                tf_broadcaster.reset();
                aruco_parameters.reset();
                detector.reset();
                detection_pub.reset();
                debug_pub.reset();
                boards.clear();

                return CallbackReturn::SUCCESS;
            }

        protected:
            void retrieveParameters() {
                params = param_listener.get_params();

                updateDetectorParams();
                updateArucoParams();

                logger.info("Camera Base Topic: {}", params.cam_base_topic);
                logger.info("Marker Dictionary name: {}", params.marker_dict);

                logger.info("Assume images are rectified: {}", params.image_is_rectified ? "YES" : "NO");
                if (params.output_frame.empty()) {
                    logger.info("Marker detections will be published in the camera frame");
                    transform_poses = false;
                } else {
                    logger.info("Marker detections will be transformed to \'{}\' frame", params.output_frame);
                    transform_poses = true;
                }
                logger.info("TF publishing is {}", params.publish_tf ? "enabled" : "disabled");
                logger.info("Marker size: {} meters", params.marker_size);
                logger.info("Pose selector strategy: {}", params.pose_selector.strategy);
                logger.info("Aruco Parameters:");

                logger.info(" * adaptiveThreshWinSizeMin: {}", aruco_parameters->adaptiveThreshWinSizeMin);
                logger.info(" * adaptiveThreshWinSizeMax: {}", aruco_parameters->adaptiveThreshWinSizeMax);
                logger.info(" * adaptiveThreshWinSizeStep: {}", aruco_parameters->adaptiveThreshWinSizeStep);
                logger.info(" * adaptiveThreshConstant: {}", aruco_parameters->adaptiveThreshConstant);
                logger.info(" * minMarkerPerimeterRate: {}", aruco_parameters->minMarkerPerimeterRate);
                logger.info(" * maxMarkerPerimeterRate: {}", aruco_parameters->maxMarkerPerimeterRate);
                logger.info(" * polygonalApproxAccuracyRate: {}", aruco_parameters->polygonalApproxAccuracyRate);
                logger.info(" * minCornerDistanceRate: {}", aruco_parameters->minCornerDistanceRate);
                logger.info(" * minDistanceToBorder: {}", aruco_parameters->minDistanceToBorder);
                logger.info(" * minMarkerDistanceRate: {}", aruco_parameters->minMarkerDistanceRate);
                logger.info(" * markerBorderBits: {}", aruco_parameters->markerBorderBits);
                logger.info(" * perspectiveRemovePixelPerCell: {}", aruco_parameters->perspectiveRemovePixelPerCell);
                logger.info(" * perspectiveRemoveIgnoredMarginPerCell: {}", aruco_parameters->perspectiveRemoveIgnoredMarginPerCell);
                logger.info(" * maxErroneousBitsInBorderRate: {}", aruco_parameters->maxErroneousBitsInBorderRate);
                logger.info(" * minOtsuStdDev: {}", aruco_parameters->minOtsuStdDev);
                logger.info(" * errorCorrectionRate: {}", aruco_parameters->errorCorrectionRate);
                static std::unordered_map<int, std::string_view> crmethod = {{0, "NONE"}, {1, "SUBPIX"}, {2, "CONTOUR"}};
                logger.info(" * cornerRefinementMethod: {} ({})", aruco_parameters->cornerRefinementMethod, crmethod[aruco_parameters->cornerRefinementMethod]);
                logger.info(" * cornerRefinementWinSize: {}", aruco_parameters->cornerRefinementWinSize);
                logger.info(" * cornerRefinementMaxIterations: {}", aruco_parameters->cornerRefinementMaxIterations);
                logger.info(" * cornerRefinementMinAccuracy: {}", aruco_parameters->cornerRefinementMinAccuracy);
                logger.info(" * detectInvertedMarker: {}", aruco_parameters->detectInvertedMarker ? "TRUE" : "FALSE");

                #if CV_VERSION_MAJOR > 4 || CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 6
                logger.info(" * useAruco3Detection: {}", aruco_parameters->useAruco3Detection ? "TRUE" : "FALSE");
                logger.info(" * minSideLengthCanonicalImg: {}", aruco_parameters->minSideLengthCanonicalImg);
                logger.info(" * minMarkerLengthRatioOriginalImg: {}", aruco_parameters->minMarkerLengthRatioOriginalImg);
                #endif
            }

            void updateDetectorParams() {
                detector_params.marker_size = params.marker_size;
                detector_params.pose_selector.debug = params.pose_selector.debug;
                detector_params.pose_selector.strategy = parse_selector_strategy(params.pose_selector.strategy);
            }

            void updateArucoParams() {
                aruco_parameters->adaptiveThreshWinSizeMin = params.aruco.adaptiveThreshWinSizeMin;
                aruco_parameters->adaptiveThreshWinSizeMax = params.aruco.adaptiveThreshWinSizeMax;
                aruco_parameters->adaptiveThreshWinSizeStep = params.aruco.adaptiveThreshWinSizeStep;
                aruco_parameters->adaptiveThreshConstant = params.aruco.adaptiveThreshConstant;
                aruco_parameters->minMarkerPerimeterRate = params.aruco.minMarkerPerimeterRate;
                aruco_parameters->maxMarkerPerimeterRate = params.aruco.maxMarkerPerimeterRate;
                aruco_parameters->polygonalApproxAccuracyRate = params.aruco.polygonalApproxAccuracyRate;
                aruco_parameters->minCornerDistanceRate = params.aruco.minCornerDistanceRate;
                aruco_parameters->minDistanceToBorder = params.aruco.minDistanceToBorder;
                aruco_parameters->minMarkerDistanceRate = params.aruco.minMarkerDistanceRate;
                aruco_parameters->markerBorderBits = params.aruco.markerBorderBits;
                aruco_parameters->perspectiveRemovePixelPerCell = params.aruco.perspectiveRemovePixelPerCell;
                aruco_parameters->perspectiveRemoveIgnoredMarginPerCell = params.aruco.perspectiveRemoveIgnoredMarginPerCell;
                aruco_parameters->maxErroneousBitsInBorderRate = params.aruco.maxErroneousBitsInBorderRate;
                aruco_parameters->minOtsuStdDev = params.aruco.minOtsuStdDev;
                aruco_parameters->errorCorrectionRate = params.aruco.errorCorrectionRate;

                #if CV_VERSION_MAJOR > 4 || CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
                aruco_parameters->cornerRefinementMethod = static_cast<cv::aruco::CornerRefineMethod>(params.aruco.cornerRefinementMethod);
                #else
                aruco_parameters->cornerRefinementMethod = params.aruco.cornerRefinementMethod;
                #endif

                aruco_parameters->cornerRefinementWinSize = params.aruco.cornerRefinementWinSize;
                aruco_parameters->cornerRefinementMaxIterations = params.aruco.cornerRefinementMaxIterations;
                aruco_parameters->cornerRefinementMinAccuracy = params.aruco.cornerRefinementMinAccuracy;
                aruco_parameters->detectInvertedMarker = params.aruco.detectInvertedMarker;

                #if CV_VERSION_MAJOR > 4 || CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 6
                aruco_parameters->useAruco3Detection = params.aruco.useAruco3Detection;
                aruco_parameters->minSideLengthCanonicalImg = params.aruco.minSideLengthCanonicalImg;
                aruco_parameters->minMarkerLengthRatioOriginalImg = params.aruco.minMarkerLengthRatioOriginalImg;
                #endif
            }

            void loadBoards() {
                logger.info("Trying to load board descriptions from {}", params.board_descriptions_path);

                std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>> loaded;
                if (std::string err; !BoardLoader::loadFromFile(params.board_descriptions_path, detector->getDictionary(),
                                                                loaded, err)) {
                    logger.error("Error loading board from file: {}", err);
                    return;
                }
                boards = std::move(loaded);
                for (const auto& name : boards | std::views::keys) {
                    logger.info("Successfully loaded configuration for board '{}'", name);
                }
            }

            void callbackCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& cam_info) {
                detector->updateCameraInfo(*cam_info, params.image_is_rectified);

                if (!cam_info_retrieved) {
                    logger.info("First camera info retrieved.");
                    cam_info_retrieved = true;
                }
            }

            void callbackCompressedImage(const sensor_msgs::msg::CompressedImage::ConstSharedPtr& img_msg) {
                if (!shouldProcessImgMsg(img_msg)) {
                    return;
                }

                const auto cv_ptr = cv_bridge::toCvCopy(img_msg, "bgr8");
                processImage(cv_ptr);
            }

            void callbackImage(const sensor_msgs::msg::Image::ConstSharedPtr& img_msg) {
                if (!shouldProcessImgMsg(img_msg)) {
                    return;
                }

                cv_bridge::CvImageConstPtr cv_ptr;
                if (sensor_msgs::image_encodings::hasAlpha(img_msg->encoding)) {
                    cv_ptr = cv_bridge::toCvCopy(img_msg, "bgr8");
                } else {
                    cv_ptr = cv_bridge::toCvShare(img_msg);
                }
                processImage(cv_ptr);
            }

            template <typename ImgMsgT>
            bool shouldProcessImgMsg(const ImgMsgT& img_msg) {
                // NOLINTNEXTLINE(*-pro-type-reinterpret-cast)
                logger.debug("Image message address [SUBSCRIBE]:\t{}", reinterpret_cast<const void*>(img_msg.get()));

                if (!cam_info_retrieved) {
                    logger.debug("Camera info not retrieved yet. Ignoring image...");
                    return false;
                }

                if (img_msg->header.stamp == last_msg_stamp) {
                    logger.debug("The new image has the same timestamp as the previous one (duplicate frame?). Ignoring...");
                    return false;
                }

                last_msg_stamp = img_msg->header.stamp;

                // We're ready to go, remember the current time to measure callback performance.
                callback_start_time = get_clock()->now();

                return true;
            }

            void processImage(const cv_bridge::CvImageConstPtr& cv_ptr) {
                std::vector<int> marker_ids;
                std::vector<std::vector<cv::Point2f>> marker_corners;
                std::vector<std::vector<cv::Point2f>> rejected_corners;
                detector->detect(cv_ptr->image, marker_ids, marker_corners, rejected_corners);

                std::vector<cv::Vec3d> rotations_final;
                std::vector<cv::Vec3d> translations_final;

                ros_aruco_opencv_msgs::msg::ArucoDetections detections;
                detections.header.frame_id = cv_ptr->header.frame_id;
                detections.header.stamp = cv_ptr->header.stamp;

                detector->estimateMarkerPoses(marker_ids, marker_corners, detections.markers, rotations_final, translations_final);

                for (auto& marker : detections.markers) {
                    marker.header.frame_id = cv_ptr->header.frame_id;
                    marker.header.stamp = cv_ptr->header.stamp;
                }

                detector->estimateBoardPoses(marker_ids, marker_corners, detections.boards, rotations_final, translations_final);

                detections.rejected_markers.resize(rejected_corners.size());
                for (auto i = 0u; i < rejected_corners.size(); ++i) {
                    const auto& corners = rejected_corners.at(i);

                    for (auto j = 0u; j < corners.size(); ++j) {
                        const auto& point = corners.at(j);
                        auto& corner = detections.rejected_markers.at(i).corners.at(j);
                        corner.x = point.x;
                        corner.y = point.y;
                        corner.z = 0;
                    }
                }

                if (transform_poses && (!detections.markers.empty() || !detections.boards.empty())) {
                    detections.header.frame_id = params.output_frame;
                    geometry_msgs::msg::TransformStamped cam_to_output;
                    // Retrieve camera -> output_frame transform
                    try {
                        cam_to_output = tf_buffer->lookupTransform(
                            params.output_frame,
                            cv_ptr->header.frame_id,
                            cv_ptr->header.stamp,
                            rclcpp::Duration::from_seconds(1.0)
                        );
                    } catch (tf2::TransformException& ex) {
                        logger.error("Error while looking up transform from camera to output: {}", ex.what());
                        return;
                    }
                    for (auto& marker_pose : detections.markers) {
                        tf2::doTransform(marker_pose.pose, marker_pose.pose, cam_to_output);
                    }
                    for (auto& board_pose : detections.boards) {
                        tf2::doTransform(board_pose.pose, board_pose.pose, cam_to_output);
                    }
                }

                if (params.publish_tf && !detections.markers.empty()) {
                    std::vector<geometry_msgs::msg::TransformStamped> transforms;
                    for (auto& marker_pose : detections.markers) {
                        geometry_msgs::msg::TransformStamped transform;
                        transform.header.stamp = detections.header.stamp;
                        transform.header.frame_id = detections.header.frame_id;
                        transform.child_frame_id = fmt::format("marker_{}", marker_pose.id);
                        tf2::Transform tf_transform;
                        tf2::fromMsg(marker_pose.pose, tf_transform);
                        transform.transform = tf2::toMsg(tf_transform);
                        transforms.push_back(transform);
                    }
                    for (auto& board_pose : detections.boards) {
                        geometry_msgs::msg::TransformStamped transform;
                        transform.header.stamp = detections.header.stamp;
                        transform.header.frame_id = detections.header.frame_id;
                        transform.child_frame_id = fmt::format("board_{}", board_pose.board_name);
                        tf2::Transform tf_transform;
                        tf2::fromMsg(board_pose.pose, tf_transform);
                        transform.transform = tf2::toMsg(tf_transform);
                        transforms.push_back(transform);
                    }
                    tf_broadcaster->sendTransform(transforms);
                }

                detection_pub->publish(detections);

                if (debug_pub->get_subscription_count() > 0) {
                    const auto debug_cv_ptr = std::make_shared<cv_bridge::CvImage>();
                    debug_cv_ptr->header = cv_ptr->header;
                    debug_cv_ptr->encoding = cv_ptr->encoding;
                    debug_cv_ptr->image = cv_ptr->image.clone();
                    cv::aruco::drawDetectedMarkers(debug_cv_ptr->image, marker_corners, marker_ids);

                    // rejected markers
                    cv::aruco::drawDetectedMarkers(debug_cv_ptr->image, rejected_corners, cv::noArray(), cv::Scalar(100, 0, 255));

                    {
                        cv::Mat camera_matrix;
                        cv::Mat distortion_coeffs;
                        detector->getIntrinsics(camera_matrix, distortion_coeffs);

                        for (auto i = 0u; i < rotations_final.size(); i++) {
                            cv::drawFrameAxes(
                                debug_cv_ptr->image,
                                camera_matrix, distortion_coeffs,
                                rotations_final.at(i),
                                translations_final.at(i),
                                0.2, 3
                            );
                        }
                    }

                    auto debug_img = std::make_unique<sensor_msgs::msg::Image>();
                    debug_cv_ptr->toImageMsg(*debug_img);
                    debug_pub->publish(std::move(debug_img));
                }

                const auto callback_end_time = get_clock()->now();
                double whole_callback_duration = (callback_end_time - callback_start_time).seconds();
                double image_send_duration = (callback_start_time - cv_ptr->header.stamp).seconds();

                logger.debug(
                    "Image callback completed. The callback started {:.4f}s after the image frame was grabbed and completed its execution in {:.4f} s.",
                    image_send_duration, whole_callback_duration
                );
            }
        };

        class ArucoTrackerAutostart : public ArucoTracker {
        public:
            explicit ArucoTrackerAutostart(const rclcpp::NodeOptions& options)
                : ArucoTracker(options) {
                if (const auto new_state = configure(); new_state.label() == "inactive") {
                    activate();
                }
            }
        };
    }
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ros_aruco_opencv::ArucoTracker)

RCLCPP_COMPONENTS_REGISTER_NODE(ros_aruco_opencv::ArucoTrackerAutostart)
