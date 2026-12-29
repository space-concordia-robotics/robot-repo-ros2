#include "foc2-gui/widgets/map/layers/nav2_path_layer.hpp"

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>
#include <libassert/assert.hpp>
#include <mapbox/geojson.hpp>
#include <mln/style/style.hpp>
#include <mln/style/expression/coalesce.hpp>
#include <mln/style/expression/dsl.hpp>
#include <mln/style/layers/line_layer.hpp>
#include <mln/style/sources/geojson_source.hpp>
#include <nav_msgs/msg/path.hpp>

using geographic_msgs::msg::GeoPoint;

static constexpr auto NAV2_PATH_LAYER_ID = "nav2-path";
static constexpr auto NAV2_PATH_SOURCE_ID = "nav2-path-source";

Nav2PathLayerManager::Nav2PathLayerManager(ImApplication& application, MapWidget& widget) : MaplibreLayerManager(application, widget) {
    // TODO 2026-12-20 (Will Free): unsmoothed plan? (/unsmoothed_plan)

    global_subscription = application.create_subscription<Path>(
        "/plan",
        rclcpp::BestAvailableQoS(),
        [this](Path::UniquePtr msg) {
            onPath(std::move(msg), true);
        }
    );

    local_subscription = application.create_subscription<Path>(
        "/local_plan",
        rclcpp::BestAvailableQoS(),
        [this](Path::UniquePtr msg) {
            onPath(std::move(msg), false);
        }
    );
}

Nav2PathLayerManager::~Nav2PathLayerManager() {
    // TODO 2026-12-19 (Will Free): make sure that it has been uninstalled?

    ASSERT(path_layer == nullptr, "Destructor was called, but path layer was not reset");
    ASSERT(path_source == nullptr, "Destructor was called, but path source was not reset");
}

void Nav2PathLayerManager::install(mln::style::Style& style) {
    std::scoped_lock lock(mutex);

    has_update = true;

    auto source = std::make_unique<mln::style::GeoJSONSource>(NAV2_PATH_SOURCE_ID);
    path_source = source.get();

    source->setGeoJSON(mln::GeoJSON(mln::FeatureCollection()));
    style.addSource(std::move(source));

    {
        auto layer = std::make_unique<mln::style::LineLayer>(NAV2_PATH_LAYER_ID, NAV2_PATH_SOURCE_ID);

        using namespace mln::style::expression;

        layer->setLineWidth(4.0);

        // TODO 2026-12-20 (Will Free): lower opacity for global plan, higher opacity for local plan?
        layer->setLineOpacity(0.75);

        // TODO 2026-12-19 (Will Free): dashed?
        // TODO 2026-12-19 (Will Free): line sorting?

        layer->setLineColor(
            mln::style::PropertyExpression<mln::Color>(
                std::make_unique<Coalesce>(
                    type::Color,
                    dsl::vec(
                        dsl::toColor(dsl::get("line_color"))
                    )
                )
            )
        );

        layer->setLineCap(mln::style::LineCapType::Round);
        layer->setLineJoin(mln::style::LineJoinType::Round);

        path_layer = layer.get();

        style.addLayer(std::move(layer));
    }
}

void Nav2PathLayerManager::uninstall(mln::style::Style& style) {
    std::scoped_lock lock(mutex);

    const auto removed_layer = ASSERT_VAL(style.removeLayer(NAV2_PATH_LAYER_ID), "Could not find layer to remove");
    const auto removed_source = ASSERT_VAL(style.removeSource(NAV2_PATH_SOURCE_ID), "Could not find source to remove");

    ASSERT(removed_layer.get() == path_layer, "Removed layer was not stored layer");
    ASSERT(removed_source.get() == path_source, "Removed source was not stored source");

    path_layer = nullptr;
    path_source = nullptr;
}

bool Nav2PathLayerManager::update() {
    std::scoped_lock lock(mutex);

    ASSERT(path_layer != nullptr, "Path layer was not initialized");
    ASSERT(path_source != nullptr, "Path source was not initialized");

    if (!has_update)
        return false;

    // TODO 2026-12-20 (Will Free): update throttling?

    has_update = false;

    auto collection = mln::FeatureCollection();

    namespace geojson = mapbox::geojson;

    const auto add_line = [&collection](const std::vector<GeoPoint>& points, std::array<float, 4> color) {
        auto properties = std::unordered_map<std::string, mln::Value>();

        properties["line_color"] = mln::Color(color.data()).stringify();

        auto line = geojson::line_string();

        for (const auto& point : points) {
            line.emplace_back(point.longitude, point.latitude);
        }

        collection.emplace_back(std::move(line), std::move(properties));
    };

    add_line(global_path, {0.1, 1, 0, 1});
    add_line(local_path, {1, 0.3, 1, 1});

    // TODO 2026-12-20 (Will Free): navigation trail (i.e. the path taken for the current navigation)
    // TODO 2026-12-20 (Will Free): session trail (i.e. the path taken for the current session)

    path_source->setGeoJSON(mln::GeoJSON(std::move(collection)));

    return true;
}

void Nav2PathLayerManager::enable() {
    std::scoped_lock lock(mutex);

    ASSERT(path_layer != nullptr, "Path layer was not initialized");
    ASSERT(path_source != nullptr, "Path source was not initialized");

    path_layer->setVisibility(mln::style::VisibilityType::Visible);
}

void Nav2PathLayerManager::disable() {
    std::scoped_lock lock(mutex);

    ASSERT(path_layer != nullptr, "Path layer was not initialized");
    ASSERT(path_source != nullptr, "Path source was not initialized");

    path_layer->setVisibility(mln::style::VisibilityType::None);
}

// ReSharper disable once CppPassValueParameterByConstReference
void Nav2PathLayerManager::onPath(Path::UniquePtr msg, bool global) {
    widget.toLatLong(msg->poses, [this, global](const std::vector<GeoPoint>& points) {
        std::scoped_lock lock(mutex);

        has_update = true;

        // TODO 2026-12-20 (Will Free): filter paths to remove points that are too close together?
        //  I think that this might be preventing any smoothing from taking place, but I'm not 100% sure

        if (global) {
            global_path = points;
        } else {
            local_path = points;
        }
    });
}
