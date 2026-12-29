#include "foc2-gui/widgets/map/layers/navsat_fix_layer.hpp"

#include <cstddef>
#include <fstream>
#include <stb_image.h>
#include <libassert/assert.hpp>
#include <mln/style/layers/location_indicator_layer.hpp>

#include "foc2-gui/util/resources.hpp"

static constexpr auto NAVSAT_LAYER_ID = "location-indicator";

namespace {
    mln::PremultipliedImage premultiply(mln::UnassociatedImage&& src) { // NOLINT(*-rvalue-reference-param-not-moved)
        mln::PremultipliedImage dst;

        dst.size = src.size;
        src.size = {0, 0};
        dst.data = std::move(src.data);

        uint8_t* data = dst.data.get();
        for (size_t i = 0; i < dst.bytes(); i += 4) {
            // NOLINTBEGIN(*-pro-bounds-pointer-arithmetic, *-identifier-length)
            uint8_t& r = data[i + 0];
            uint8_t& g = data[i + 1];
            uint8_t& b = data[i + 2];
            const uint8_t& a = data[i + 3];
            // NOLINTEND(*-pro-bounds-pointer-arithmetic, *-identifier-length)
            r = (r * a + 127) / 255;
            g = (g * a + 127) / 255;
            b = (b * a + 127) / 255;
        }

        return dst;
    }

    mln::PremultipliedImage load_resource_image(const std::string& path) {
        int x, y, n; // NOLINT(*-isolate-declaration, *-init-variables, *-identifier-length)
        const auto filename = RESOURCES_DIR / path;
        const auto data = stbi_load(filename.c_str(), &x, &y, &n, 4);

        auto image = mln::UnassociatedImage(mln::Size(x, y), data, static_cast<std::size_t>(x) * y * 4);
        free(data); // NOLINT(*-owning-memory, *-no-malloc)
        return premultiply(std::move(image));
    }

    double calculate_accuracy_radius(const sensor_msgs::msg::NavSatFix& fix) {
        if (fix.position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
            return 0;
        }

        const auto var_east = fix.position_covariance.at(0);
        const auto cov_northeast = fix.position_covariance.at(1);
        const auto var_north = fix.position_covariance.at(4);

        if (!std::isfinite(var_east) || !std::isfinite(var_north) || !std::isfinite(cov_northeast) || var_east < 0.0 || var_north < 0.0) {
            return 0;
        }

        const auto rms = std::sqrt(var_east + var_north + std::hypot(var_east - var_north, 2.0 * cov_northeast * cov_northeast));

        static constexpr auto CONFIDENCE = 0.95;

        static const auto CHI_SQUARED = -2 * std::log(1.0 - CONFIDENCE);

        static const auto CONFIDENCE_MULTIPLIER = std::sqrt(CHI_SQUARED) / std::numbers::sqrt2;

        // 95th percentile confidence radius
        return rms * CONFIDENCE_MULTIPLIER;
    }

    mln::Color premultiply(mln::Color color) {
        color.r *= color.a;
        color.g *= color.a;
        color.b *= color.a;
        return color;
    }
}

NavsatFixLayerManager::NavsatFixLayerManager(ImApplication& application, MapWidget& widget)
    : MaplibreLayerManager(application, widget) {
    subscription = application.create_subscription<NavSatFix>(
        "/rover/gps/fix",
        rclcpp::SensorDataQoS(),
        [this](const NavSatFix::ConstSharedPtr& msg) {
            onNavSatFix(msg);
        }
    );
}

NavsatFixLayerManager::~NavsatFixLayerManager() {
    ASSERT(puck_layer == nullptr, "Destructor was called, but puck layer was not reset");
}

void NavsatFixLayerManager::install(mln::style::Style& style) {
    std::scoped_lock lock(mutex);

    auto puck_layer = std::make_unique<mln::style::LocationIndicatorLayer>(NAVSAT_LAYER_ID);

    using namespace mln::style::expression;

    // TODO 2026-11-30 (Will Free): mess around with these to figure out what looks decent

    puck_layer->setLocationTransition(mln::style::TransitionOptions(mln::Duration::zero(), mln::Duration::zero()));

    puck_layer->setLocation(std::array<double, 3>{0, 0, 0});
    puck_layer->setAccuracyRadius(50);
    puck_layer->setAccuracyRadiusColor(premultiply(mln::Color{0.0, 1.0, 0.0, 0.2}));

    puck_layer->setBearingTransition(mln::style::TransitionOptions(mln::Duration::zero(), mln::Duration::zero()));
    puck_layer->setBearing(mln::style::Rotation(0.0));

    puck_layer->setAccuracyRadiusBorderColor(premultiply(mln::Color{0.0, 1.0, 0.2, 0.4}));
    puck_layer->setTopImageSize(0.18);
    puck_layer->setBearingImageSize(0.26);
    puck_layer->setShadowImageSize(0.15);
    puck_layer->setImageTiltDisplacement(6.5);
    puck_layer->setPerspectiveCompensation(0.9);

    style.addImage(std::make_unique<mln::style::Image>("puck", load_resource_image("puck.png"), 1.0));
    style.addImage(std::make_unique<mln::style::Image>("puck_shadow", load_resource_image("puck_shadow.png"), 1.0));
    style.addImage(std::make_unique<mln::style::Image>("puck_hat", load_resource_image("puck_hat.png"), 1.0));


    puck_layer->setBearingImage(Image("puck"));
    puck_layer->setShadowImage(Image("puck_shadow"));
    puck_layer->setTopImage(Image("puck_hat"));

    this->puck_layer = puck_layer.get();
    style.addLayer(std::move(puck_layer));
}

void NavsatFixLayerManager::uninstall(mln::style::Style& style) {
    const auto removed_layer = ASSERT_VAL(style.removeLayer(NAVSAT_LAYER_ID), "Could not find layer to remove");

    ASSERT(removed_layer.get() == this->puck_layer, "Removed layer was not stored layer");

    this->puck_layer = nullptr;
}

bool NavsatFixLayerManager::update() {
    std::scoped_lock lock(mutex);

    ASSERT(puck_layer != nullptr, "Puck layer was not initialized");

    if (!has_update)
        return false;

    has_update = false;

    puck_layer->setLocation(std::array<double, 3>{fix.latitude, fix.longitude, 0});
    puck_layer->setAccuracyRadius(calculate_accuracy_radius(fix));

    // TODO 2026-11-20 (Will Free): set bearing
    // marker_layer->setBearing()
    return true;
}

void NavsatFixLayerManager::enable() {
    std::scoped_lock lock(mutex);

    ASSERT(puck_layer != nullptr, "Puck layer was not initialized");

    puck_layer->setVisibility(mln::style::VisibilityType::Visible);
}

void NavsatFixLayerManager::disable() {
    std::scoped_lock lock(mutex);

    ASSERT(puck_layer != nullptr, "Puck layer was not initialized");

    puck_layer->setVisibility(mln::style::VisibilityType::None);
}

void NavsatFixLayerManager::onNavSatFix(const NavSatFix::ConstSharedPtr& msg) {
    std::scoped_lock lock(mutex);

    fix = *msg; // copy fix
    has_update = true;
}
