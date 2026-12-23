#pragma once

#include <nav_msgs/msg/path.hpp>

#include "layer_manager.hpp"

namespace mln::style {
    class LineLayer;
}

class Nav2PathLayerManager : public MaplibreLayerManager {
    using Path = nav_msgs::msg::Path;

public:
    Nav2PathLayerManager(ImApplication& application, MapWidget& widget);

    ~Nav2PathLayerManager() override;

    Nav2PathLayerManager(Nav2PathLayerManager&& other) = delete;
    Nav2PathLayerManager(const Nav2PathLayerManager& other) = delete;

    Nav2PathLayerManager& operator=(const Nav2PathLayerManager& other) = delete;
    Nav2PathLayerManager& operator=(Nav2PathLayerManager&& other) = delete;

    void install(mln::style::Style& style) override;
    void uninstall(mln::style::Style& style) override;
    void update() override;
    void enable() override;
    void disable() override;

private:
    rclcpp::Subscription<Path>::SharedPtr global_subscription;
    rclcpp::Subscription<Path>::SharedPtr local_subscription;

    std::vector<geographic_msgs::msg::GeoPoint> global_path;
    std::vector<geographic_msgs::msg::GeoPoint> local_path;

    bool has_update = false;
    std::mutex mutex;

    mln::style::GeoJSONSource* path_source = nullptr;
    mln::style::LineLayer* path_layer = nullptr;

    void onPath(Path::UniquePtr msg, bool global);
};
