#pragma once

#include <memory>
#include <mutex>
#include <vector>
#include <mln/style/style.hpp>
#include <geographic_msgs/msg/geo_point.hpp>
#include <ros_aruco_opencv_msgs/msg/aruco_detections.hpp>

#include "layer_manager.hpp"
#include "foc2-gui/util/boost_geometry_util.hpp"

class ArucoMarkerLayerManager : public MaplibreLayerManager {
    struct DetectedArucoMarker {
        uint32_t id = 0;

        /**
         * The mean position of the marker in the ECEF frame.
         *
         * This is used for the online mean to avoid round-off due to repeated conversions.
         */
        Eigen::Vector3d position;

        /**
         * The number of samples incorporated into the mean position.
         */
        std::size_t samples;

        /**
         * The position of the marker in the WGS 84 frame.
         *
         * This is always re-computed from the position every time it's updated.
         */
        geographic_msgs::msg::GeoPoint geo_point;
    };

    using ArucoDetections = ros_aruco_opencv_msgs::msg::ArucoDetections;

public:
    explicit ArucoMarkerLayerManager(ImApplication& application, MapWidget& widget);

    ~ArucoMarkerLayerManager() override;

    ArucoMarkerLayerManager(ArucoMarkerLayerManager&& other) = delete;
    ArucoMarkerLayerManager(const ArucoMarkerLayerManager& other) = delete;

    ArucoMarkerLayerManager& operator=(const ArucoMarkerLayerManager& other) = delete;
    ArucoMarkerLayerManager& operator=(ArucoMarkerLayerManager&& other) = delete;

    void install(mln::style::Style& style) override;

    void uninstall(mln::style::Style& style) override;

    bool update() override;

    void enable() override;

    void disable() override;

private:
    rclcpp::Subscription<ArucoDetections>::SharedPtr subscription;

    /**
     * The position of a marker in the ECEF frame and an index into detected_markers.
     */
    using TreeEntry = std::pair<Eigen::Vector3d, std::size_t>;

    /**
     * Spatial index for efficient lookup of detected tags by position.
     *
     * Must always be updated in tandem with detected_markers.
     *
     * The max size of 32 was chosen arbitrarily by looking at these graphs:
     * https://www.boost.org/doc/libs/latest/libs/geometry/doc/html/geometry/spatial_indexes/introduction.html
     */
    bgi::rtree<TreeEntry, bgi::quadratic<32>> marker_tree;

    /**
     * Stores the list of markers that have been detected so far.
     *
     * Must always be updated in tandem with marker_tree
     */
    std::vector<DetectedArucoMarker> detected_markers;

    bool has_update = false;
    std::mutex mutex;

    mln::style::GeoJSONSource* marker_source = nullptr;
    mln::style::SymbolLayer* marker_layer = nullptr;

    void onArucoDetections(const ArucoDetections::ConstSharedPtr& msg);
};
