#pragma once

#include <ros2_fmt_logger/logger.hpp>

#include "foc2-gui/im_application.hpp"
#include "../map_widget.hpp"

class MaplibreLayerManager {
public:
    explicit MaplibreLayerManager(ImApplication& application, MapWidget& widget)
        : widget(widget), application(application), logger(application.get_logger()) {}

    virtual ~MaplibreLayerManager() = default;

    MaplibreLayerManager(const MaplibreLayerManager& other) = delete;
    MaplibreLayerManager(MaplibreLayerManager&& other) noexcept = delete;

    MaplibreLayerManager& operator=(const MaplibreLayerManager& other) = delete;
    MaplibreLayerManager& operator=(MaplibreLayerManager&& other) = delete;

    virtual void install(mln::style::Style& style) = 0;
    virtual void uninstall(mln::style::Style& style) = 0;

    virtual bool update() = 0;

    virtual void enable() = 0;
    virtual void disable() = 0;

protected:
    // NOLINTBEGIN(*-non-private-member-variables-in-classes)
    std::reference_wrapper<MapWidget> widget;
    std::reference_wrapper<ImApplication> application;
    ros2_fmt_logger::Logger logger;
    // NOLINTEND(*-non-private-member-variables-in-classes)
};
