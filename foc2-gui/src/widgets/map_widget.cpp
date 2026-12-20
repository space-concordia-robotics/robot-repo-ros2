#include "foc2-gui/widgets/map_widget.hpp"

#include <fstream>
#include <imgui.h>
#include <SDL3/SDL_video.h>
#include <libassert/assert.hpp>
#include <magic_enum/magic_enum.hpp>
#include <mln/gfx/backend_scope.hpp>
#include <mln/gl/renderable_resource.hpp>
#include <mln/map/map.hpp>
#include <mln/map/map_options.hpp>
#include <mln/renderer/renderer.hpp>
#include <mln/storage/database_file_source.hpp>
#include <mln/storage/file_source.hpp>
#include <mln/storage/file_source_manager.hpp>
#include <mln/style/style.hpp>
#include <mln/util/action_journal_options.hpp>
#include <geographic_msgs/msg/geo_point.hpp>

#include "foc2-gui/util/imgui_formatters.hpp"
#include "foc2-gui/util/mln_tf2_convert.hpp"
#include "foc2-gui/util/resources.hpp"
#include "foc2-gui/widgets/map/renderer_backend.hpp"
#include "foc2-gui/widgets/map/renderer_frontend.hpp"
#include "foc2-gui/widgets/map/layers/aruco_detections_layer.hpp"
#include "foc2-gui/widgets/map/layers/layer_manager.hpp"
#include "foc2-gui/widgets/map/layers/nav2_path_layer.hpp"
#include "foc2-gui/widgets/map/layers/navsat_fix_layer.hpp"

namespace {
    std::optional<std::filesystem::path> get_cache_directory(const std::string& name) {
        // TODO 2026-05-28 (Will Free): support like osx/windows at some point.

        // NOLINTNEXTLINE(*-mt-unsafe): this is fine, because we're not calling cacheDirectory in multithreaded code, and we immediately copy the value
        if (const char* xdg = std::getenv("XDG_CACHE_HOME"))
            return std::filesystem::path(xdg) / name;
        // NOLINTNEXTLINE(*-mt-unsafe): this is fine, because we're not calling cacheDirectory in multithreaded code, and we immediately copy the value
        if (const char* home = std::getenv("HOME"))
            return std::filesystem::path(home) / ".cache" / name;

        return std::nullopt;
    }

    std::optional<std::string> get_maptiler_api_key() {
        // TODO 2026-08-10 (Will Free): add config
        // TODO 2026-08-10 (Will Free): add other fallbacks

        // NOLINTNEXTLINE(*-mt-unsafe): this is fine, because we're not calling getApiKey in multithreaded code, and we immediately copy the value
        if (const char* api_key = std::getenv("MAPTILER_API_KEY"))
            return std::string(api_key);
        else
            return std::nullopt;
    }

    std::string read_file(const std::string& filename) {
        if (const auto file = std::ifstream(filename, std::ios::binary); file.good()) {
            std::stringstream data;
            data << file.rdbuf();
            return data.str();
        } else {
            throw std::runtime_error(fmt::format("Cannot read file {}", filename));
        }
    }

    std::string read_style_json() {
        static const auto STYLE_JSON_PATH = RESOURCES_DIR / "style.json";

        return read_file(STYLE_JSON_PATH);
    }
}

using robot_localization::srv::ToLL;
using robot_localization::srv::ToLLArray;

MapWidget::MapWidget(ImApplication& application)
    : UiWidget(application) {}

MapWidget::~MapWidget() {
    if (map != nullptr) {
        auto& style = map->getStyle();

        for (auto&& layer_manager : this->layer_managers) {
            layer_manager->uninstall(style);
        }
    }

    // delete the map, then the frontend, then the backend.
    // they must be deleted in this order to properly clean up their resources.
    map = nullptr;
    renderer_frontend = nullptr;
    backend = nullptr;
}

static constexpr auto MAXIMUM_CACHE_SIZE = 2uL * 1024 * 1024 * 1024;

void MapWidget::onInit() {
    to_ll_client = application.create_client<ToLL>("/toLL");
    to_ll_array_client = application.create_client<ToLLArray>("/toLLArray");

    const auto api_key = get_maptiler_api_key();
    // TODO 2026-12-20 (Will Free): tbh, unsure if this should be an assertion.
    ASSERT(api_key.has_value(), "No api key provided for maptiler via MAPTILER_API_KEY env variable");

    const auto map_tiler_configuration = mln::TileServerOptions::MapTilerConfiguration();
    auto resource_options = mln::ResourceOptions::Default();
    resource_options
        .withApiKey(api_key.value())
        .withMaximumCacheSize(MAXIMUM_CACHE_SIZE)
        .withTileServerOptions(map_tiler_configuration);

    if (const auto cache_directory = get_cache_directory(FOC2_PACKAGE_NAME); !cache_directory.has_value()) {
        logger.error("Cannot use offline map cache: Could not find $XDG_CACHE_HOME or $HOME. you may be using an unsupported operating system.");
    } else {
        auto ec = std::error_code();
        std::filesystem::create_directories(cache_directory.value(), ec);
        if (ec) {
            logger.error("Cannot use offline map cache: Could not create directory {} due to OS error: {} ({})", ec.message(), ec.value());
        } else {
            resource_options.withCachePath(cache_directory.value() / "cache.sqlite");
        }
    }

    const auto client_options = mln::ClientOptions();

    backend = std::make_unique<SDL3OpenGLRendererBackend>(
        ASSERT_VAL(SDL_GL_GetCurrentWindow(), "Could not get current OpenGL window", SDL_GetError()),
        ASSERT_VAL(SDL_GL_GetCurrentContext(), "Could not get current OpenGL context", SDL_GetError())
    );

    backend->resize(size);

    const auto database_file_source = std::static_pointer_cast<mln::DatabaseFileSource>(
        mln::FileSourceManager::get()->getFileSource(mln::FileSourceType::Database, resource_options, client_options)
    );
    database_file_source->setOfflineMapboxTileCountLimit(100'000);
    database_file_source->setMaximumAmbientCacheSize(MAXIMUM_CACHE_SIZE, [](const std::exception_ptr&) {});

    // TODO 2026-08-02 (Will Free): offline mode
    // const auto online_file_source = mln::FileSourceManager::get()->getFileSource(mln::FileSourceType::Network, resource_options, client_options);
    //
    // if constexpr (false) {
    //     if (online_file_source) {
    //         online_file_source->setProperty("online-status", false);
    //         logger.info("Application launched in offline mode");
    //     } else {
    //         logger.warn("Network FileSource is not available, only local requests are supported");
    //     }
    // }

    renderer_frontend = std::make_unique<SDL3OpenGLRendererFrontend>(std::make_unique<mln::Renderer>(*backend, 1.0), *this, *backend);

    const auto action_journal_options = mln::util::ActionJournalOptions();
    // TODO 2026-08-10 (Will Free): support for action journal
    // if (false) {
    //     const std::string action_journal_dir = args::get(actionJournalDirValue);
    //     action_journal_options
    //         .enable(true)
    //         .withPath(action_journal_dir);
    //     mln::Log::Info(mln::Event::General, "Action journal enabled. Logs will be written to: " + action_journal_dir);
    // }

    auto map_options = mln::MapOptions();
    map_options
        .withMapMode(mln::MapMode::Continuous)
        .withConstrainMode(mln::ConstrainMode::WidthAndHeight)
        .withFastPFOREnabled(true)
        .withSize(size)
        .withPixelRatio(1.0);


    map = std::make_unique<mln::Map>(
        *renderer_frontend,
        *this,
        map_options,
        resource_options,
        client_options,
        action_journal_options
    );

    this->configureStyle();
}

void MapWidget::onShutdown() {
    auto& style = map->getStyle();

    for (auto&& layer_manager : this->layer_managers) {
        layer_manager->uninstall(style);
    }

    // delete the map, then the frontend, then the backend.
    // they must be deleted in this order to properly clean up their resources.
    map = nullptr;
    renderer_frontend = nullptr;
    backend = nullptr;
}

void MapWidget::invalidate() {
    dirty = true;
}

void MapWidget::onDidFailLoadingMap(const mln::MapLoadError error, const std::string& reason) {
    logger.info("failed loading map: {} ({})", reason, magic_enum::enum_name(error));
}

void MapWidget::onRenderError(const std::exception_ptr exception_ptr) {
    try {
        if (exception_ptr) {
            std::rethrow_exception(exception_ptr);
        }
    } catch (const std::exception& e) {
        logger.error("MapLibre render exception: {}", e.what());
    } catch (...) {
        logger.error("MapLibre render exception: unknown");
    }
}

// NOLINTNEXTLINE(*-unnecessary-value-param): callback is intentionally copied, otherwise it can go out of scope.
void MapWidget::toLatLong(const geometry_msgs::msg::PoseStamped& pose, std::function<void(const geographic_msgs::msg::GeoPoint&)> callback) const {
    // TODO 2026-10-29 (Will Free): consider using something like icey

    geometry_msgs::msg::PoseStamped map_pose;

    try {
        map_pose = application.tfBuffer().transform(
            pose,
            // TODO 2026-10-29 (Will Free): don't hardcode target frame
            "map",
            tf2::durationFromSec(0.0)
        );
    } catch ([[maybe_unused]] const tf2::TransformException& e) {
        // TODO 2026-10-28 (Will Free): handle
        return;
    }

    const auto request = std::make_shared<ToLL::Request>();
    request->map_point = map_pose.pose.position;

    // TODO 2026-10-29 (Will Free): handle case where client is not ready

    // TODO 2026-10-29 (Will Free): handle case where future never completes (prune_pending_requests())

    to_ll_client->async_send_request(
        request,
        // ReSharper disable once CppPassValueParameterByConstReference
        [callback](rclcpp::Client<ToLL>::SharedFuture future) { // NOLINT(*-unnecessary-value-param)
            // TODO 2026-10-28 (Will Free): handle exception

            callback(future.get()->ll_point);
        }
    );
}

void MapWidget::toLatLong(
    const std::vector<geometry_msgs::msg::PoseStamped>& poses,
    // NOLINTNEXTLINE(*-unnecessary-value-param): callback is intentionally copied, otherwise it can go out of scope.
    std::function<void(const std::vector<geographic_msgs::msg::GeoPoint>&)> callback
) const {
    // TODO 2026-10-29 (Will Free): consider using something like icey

    auto map_poses = std::vector<geometry_msgs::msg::Point>();
    map_poses.reserve(poses.size());

    try {
        for (auto& pose : poses) {
            const auto map_pose = application.tfBuffer().transform(
                pose,
                // TODO 2026-10-29 (Will Free): don't hardcode target frame
                "map",
                tf2::durationFromSec(0.0)
            );

            map_poses.emplace_back(map_pose.pose.position);
        }
    } catch ([[maybe_unused]] const tf2::TransformException& e) {
        // TODO 2026-10-28 (Will Free): handle
        return;
    }

    const auto request = std::make_shared<ToLLArray::Request>();
    request->map_points = map_poses;

    // TODO 2026-10-29 (Will Free): handle case where client is not ready

    // TODO 2026-10-29 (Will Free): handle case where future never completes (prune_pending_requests())

    to_ll_array_client->async_send_request(
        request,
        // ReSharper disable once CppPassValueParameterByConstReference
        [callback](rclcpp::Client<ToLLArray>::SharedFuture future) { // NOLINT(*-unnecessary-value-param)
            // TODO 2026-10-28 (Will Free): handle exception

            callback(future.get()->ll_points);
        }
    );
}

void MapWidget::draw() {
    if (ImGui::IsWindowCollapsed())
        return;

    const auto widget_origin = ImGui::GetCursorScreenPos();
    const auto widget_size = ImGui::GetContentRegionAvail();

    // don't attempt to render widget with non-positive size
    if (widget_size.x <= 0 || widget_size.y <= 0)
        return;

    handleResize();

    // TODO 2026-08-10 (Will Free): check if entire application is focused, not just the window.
    const auto focused = ImGui::IsWindowFocused();

    if (!focused && focused != this->focused) {
        renderer_frontend->getRenderer().reduceMemoryUse();
    }
    this->focused = focused;

    run_loop.runOnce();

    // TODO 2026-10-29 (Will Free): setting dirty to true is a hack to always force re-rendering. get rid of this later.
    dirty = true;

    for (auto&& layer_manager : this->layer_managers) {
        layer_manager->update();
    }

    if (dirty && renderer_frontend) {
        dirty = false;

        const auto scope = mln::gfx::BackendScope(*backend);

        renderer_frontend->render();

        // TODO 2026-08-10 (Will Free): don't invalidate every frame, only invalidate when we actually need to re-render the map
        invalidate();
    }

    // update time after render
    run_loop.updateTime();

    ImGui::Image(
        backend->texture(),
        widget_size,
        // flip the texture because imgui wants (0,0) as the top left
        ImVec2(0, 1),
        ImVec2(1, 0)
    );

    // create invisible button to consume any clicks
    ImGui::SetCursorScreenPos(widget_origin);
    ImGui::InvisibleButton("##Maplibre Button", widget_size);

    drawContextMenu();

    handleMouse(tf2::convert<Eigen::Vector2d>(widget_origin), tf2::convert<Eigen::Vector2d>(widget_size));
}

void MapWidget::drawContextMenu() {
    if (ImGui::BeginPopup("Maplibre Context Menu")) {
        if (ImGui::MenuItem("Add Marker")) {
            // TODO 2026-11-30 (Will Free): implement
            // TODO 2026-11-30 (Will Free): assign name to marker
        }

        if (ImGui::BeginMenu("Copy")) {
            // see: https://wiki.openstreetmap.org/wiki/Precision_of_coordinates

            if (ImGui::MenuItem("Text (Plain)")) {
                // 6 decimal places is accurate down to ~11cm (at the equator), we don't need more than that
                const auto coordinates = fmt::format("{:.6f}, {:.6f}", selected_pos.latitude(), selected_pos.longitude());
                ImGui::SetClipboardText(coordinates.c_str());
            }

            if (ImGui::MenuItem("Text (DMS)")) {
                /**
                 * Formats a scalar value as degrees/minutes/seconds
                 */
                const auto to_dms = [](double value, const std::array<const char*, 2> directions) {
                    value = std::abs(value);

                    const auto degrees = static_cast<int>(value);
                    const auto minutes_total = (value - degrees) * 60.0;

                    const auto minutes = static_cast<int>(minutes_total);
                    const auto seconds = (minutes_total - minutes) * 60.0;

                    return fmt::format(
                        "{}° {}' {:.3f}\" {}",
                        degrees, minutes, seconds, value >= 0 ? directions.at(0) : directions.at(1)
                    );
                };

                const auto coordinates = fmt::format(
                    "{}, {}",
                    to_dms(selected_pos.latitude(), {"N", "S"}),
                    to_dms(selected_pos.longitude(), {"E", "W"})
                );

                ImGui::SetClipboardText(coordinates.c_str());
            }

            if (ImGui::MenuItem("YAML")) {
                const auto json_string = fmt::format("latitude: {:.6f}\nlongitude: {:.6f}", selected_pos.latitude(), selected_pos.longitude());
                ImGui::SetClipboardText(json_string.c_str());
            }

            if (ImGui::MenuItem("URL")) {
                const auto url = fmt::format(
                    "https://www.openstreetmap.org/#map={}/{:.6f}/{:.6f}",
                    static_cast<int>(map->getCameraOptions().zoom.value_or(1.0) + 1.5),
                    selected_pos.latitude(),
                    selected_pos.longitude()
                );

                ImGui::SetClipboardText(url.c_str());
            }

            ImGui::EndMenu();

        }

        if (ImGui::MenuItem("Add Goal")) {
            // TODO 2026-11-30 (Will Free): implement
        }

        if (ImGui::MenuItem("Center Map")) {
            using namespace std::chrono_literals;

            map->easeTo(mln::CameraOptions().withCenter(selected_pos), mln::AnimationOptions(350ms));
        }

        ImGui::EndPopup();
    }
}

void MapWidget::configureStyle() {
    // TODO 2026-08-10 (Will Free): settings for toggling some of the different map layers
    // TODO 2026-08-11 (Will Free): settings to swap between using maptiler & ArcGIS
    map->getStyle().loadJSON(read_style_json());

    auto& style = map->getStyle();

    this->layer_managers.push_back(std::make_unique<ArucoMarkerLayerManager>(application, *this));
    this->layer_managers.push_back(std::make_unique<Nav2PathLayerManager>(application, *this));

    // TODO 2026-11-30 (Will Free): this does not work.
    //  I do not know WHY it does not work.
    //  I have spent countless hours trying to figure out why it does not work.
    //  adding the LocationIndicatorLayer seems to cause some OpenGL error somewhere,
    //  which manifests as std::bad_alloc being thrown.
    //  however, the std::bad_alloc is not actually the cause.
    //  the error occurs before that, I just cannot diagnose what actually causes it.
    //  if you want to look into this, good luck.
    // this->layer_managers.push_back(std::make_unique<NavsatFixLayerManager>(application, *this));

    for (auto&& layer_manager : this->layer_managers) {
        layer_manager->install(style);
        layer_manager->enable();
    }

    // TODO 2026-10-20 (Will Free): custom rendering stats view, because the default one kinda looks bad ngl
    // map->enableRenderingStatsView(true);
}

void MapWidget::handleResize() {
    const auto available = ImGui::GetContentRegionAvail();

    const auto available_size = tf2::convert<mln::Size>(available);

    if (available_size == size)
        return;

    size = available_size;

    map->setSize(size);

    backend->resize(size);

    // This is only triggered when the framebuffer is resized, but not the
    // window. It can happen when you move the window between screens with a
    // different pixel ratio. We are forcing a repaint my invalidating the view,
    // which triggers a rerender with the new framebuffer dimensions.
    invalidate();
}

void MapWidget::handleMouse(const Eigen::Vector2d& widget_origin, const Eigen::Vector2d& widget_size) {
    const ImGuiIO& io = ImGui::GetIO();

    // TODO 2026-08-16 (Will Free): I'm just using a constant factor of 4 here, but really this should be taken from the imgui style
    const auto bounds = Eigen::AlignedBox2d(
        widget_origin + Eigen::Vector2d::Constant(2),
        widget_origin + widget_size - Eigen::Vector2d::Constant(2)
    );

    const auto mouse_pos = tf2::convert<Eigen::Vector2d>(io.MousePos);
    const Eigen::Vector2d local_mouse_pos = mouse_pos - bounds.min();

    const auto in_bounds = bounds.contains(mouse_pos);

    // only zoom if mouse is above map
    if (in_bounds)
        handleScroll(local_mouse_pos);

    handleMouseClick(in_bounds, local_mouse_pos);
    handleMouseMove();
}

void MapWidget::handleScroll(const Eigen::Vector2d& mouse_pos) const {
    const ImGuiIO& io = ImGui::GetIO();

    const auto wheel = io.MouseWheel;
    if (std::abs(wheel) < 1e-2)
        return;

    const auto delta = wheel * 40.0;

    const auto abs_delta = std::abs(delta);
    auto scale = 2.0 / (1.0 + std::exp(-abs_delta / 100.0));

    // Zooming out.
    if (delta < 0 && scale != 0)
        scale = 1.0 / scale;

    using namespace std::chrono_literals;

    const auto animation_options = mln::AnimationOptions(150ms);

    map->scaleBy(scale, tf2::convert<mln::ScreenCoordinate>(mouse_pos), animation_options);
}

void MapWidget::handleMouseMove() const {
    const ImGuiIO& io = ImGui::GetIO();

    const auto delta = io.MouseDelta;

    // did not move, or current/previous position was invalid
    if (delta.x == 0.0 && delta.y == 0.0)
        return;

    if (tracking) {
        map->moveBy(tf2::convert<mln::ScreenCoordinate>(delta));
    } else if (rotating) {
        map->rotateBy(tf2::convert<mln::ScreenCoordinate>(io.MousePosPrev), tf2::convert<mln::ScreenCoordinate>(io.MousePos));
    } else if (pitching) {
        map->pitchBy(delta.y / 2);
    }
}

void MapWidget::handleMouseClick(const bool in_bounds, const Eigen::Vector2d& mouse_pos) {
    const auto stop_gesture = [this] {
        rotating = false;
        pitching = false;
        tracking = false;

        map->setGestureInProgress(false);
    };

    if (ImGui::IsMouseReleased(ImGuiMouseButton_Right)) {
        stop_gesture();

        if (!in_bounds)
            return;

        const auto& io = ImGui::GetIO();

        static constexpr auto RIGHT_CLICK_MAX_DURATION = 0.2;

        static constexpr auto RIGHT_CLICK_MAX_MOVEMENT = 5.0;

        if (ImGui::GetTime() - io.MouseClickedTime[ImGuiMouseButton_Right] > RIGHT_CLICK_MAX_DURATION)
            return;

        if (ImLengthSqr(io.MousePos - io.MouseClickedPos[ImGuiMouseButton_Right]) > RIGHT_CLICK_MAX_MOVEMENT * RIGHT_CLICK_MAX_MOVEMENT)
            return;

        selected_pos = map->latLngForPixel(tf2::convert<mln::ScreenCoordinate>(mouse_pos));

        ImGui::OpenPopup("Maplibre Context Menu");

        return;
    }

    if (ImGui::IsMouseReleased(ImGuiMouseButton_Right) || ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
        stop_gesture();
        return;
    }

    // if not hovered, don't handle mouse events
    if (!in_bounds || !ImGui::IsItemHovered())
        return;

    if (ImGui::IsMouseClicked(ImGuiMouseButton_Right) || (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::IsKeyDown(ImGuiMod_Ctrl))) {
        rotating = true;
        map->setGestureInProgress(true);
        return;
    }

    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::IsKeyDown(ImGuiMod_Shift)) {
        pitching = true;
        map->setGestureInProgress(true);
        return;
    }

    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        tracking = true;
        map->setGestureInProgress(true);
        return;
    }

    if (ImGui::IsAnyMouseDown())
        return;

    stop_gesture();
}
