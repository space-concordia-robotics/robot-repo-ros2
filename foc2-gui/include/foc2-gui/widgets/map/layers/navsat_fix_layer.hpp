#pragma once

#include <memory>
#include <mln/style/style.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "layer_manager.hpp"

namespace mln::style {
    class LocationIndicatorLayer;
}

class NavsatFixLayerManager : public MaplibreLayerManager {
    using NavSatFix = sensor_msgs::msg::NavSatFix;

public:
    explicit NavsatFixLayerManager(ImApplication& application, MapWidget& widget);

    ~NavsatFixLayerManager() override;

    NavsatFixLayerManager(NavsatFixLayerManager&& other) = delete;
    NavsatFixLayerManager(const NavsatFixLayerManager& other) = delete;

    NavsatFixLayerManager& operator=(const NavsatFixLayerManager& other) = delete;
    NavsatFixLayerManager& operator=(NavsatFixLayerManager&& other) = delete;

    void install(mln::style::Style& style) override;

    void uninstall(mln::style::Style& style) override;

    bool update() override;

    void enable() override;

    void disable() override;

private:
    rclcpp::Subscription<NavSatFix>::SharedPtr subscription;

    NavSatFix fix;
    bool has_update = false;
    std::mutex mutex;

    mln::style::LocationIndicatorLayer* puck_layer = nullptr;

    void onNavSatFix(const NavSatFix::ConstSharedPtr& msg);
};
