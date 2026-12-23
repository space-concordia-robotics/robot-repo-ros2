#include "foc2-gui/im_application.hpp"

#include <chrono>
#include <cmath>
#include <imfonts.h>
#include <imgui.h>
#include <implot.h>
#include <implot3d.h>
#include <utility>
#include <SDL3/SDL.h>
#include <SDL3/SDL_error.h>
#include <SDL3/SDL_events.h>
#include <SDL3/SDL_init.h>
#include <SDL3/SDL_opengl.h>
#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl3.h>
#include <libassert/assert.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "foc2-gui/im_application_state.hpp"

// Based on Dear ImGui example "Dear ImGui: standalone example application for
// GLFW + OpenGL 3, using programmable pipeline"
// https://github.com/ocornut/imgui/blob/master/examples/example_glfw_opengl3/main.cpp

// See "Extremely Important Note" in README https://github.com/epezent/implot
// io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset' and handle
// ImDrawCmd::VtxOffset #define ImDrawIdx unsigned int

ImApplication::ImApplication(const std::string& node_name, std::string title)
    : Node(node_name),
      logger(this->get_logger()),
      title(std::move(title)) {
    tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer, this);
    state = std::make_unique<ImApplicationState>();
}

ImApplication::~ImApplication() = default;

int ImApplication::run() {
    onInit();

    using namespace std::chrono_literals;
    using namespace std::chrono;

    constexpr auto target_frame_duration = 1000.0ms / 60.0;

    while (rclcpp::ok() && !state->done) {
        std::this_thread::sleep_until(state->last_frame + target_frame_duration);

        state->last_frame = steady_clock::now();

        frame();
        onFrame();
        render();
    }
    onShutdown();
    quit();

    return 0;
}

tf2_ros::Buffer& ImApplication::tfBuffer() const {
    return *tf_buffer;
}

void ImApplication::onInit() {}

void ImApplication::onFrame() {}

int ImApplication::init() {
    SDL_SetHint(SDL_HINT_VIDEO_WAYLAND_SCALE_TO_DISPLAY, "1");

    // Setup window
    constexpr SDL_InitFlags sdl_init_flags = SDL_INIT_VIDEO | SDL_INIT_GAMEPAD;
    ASSERT(SDL_Init(sdl_init_flags), "SDL failed to initialize", SDL_GetError());

    // Create window with graphics context
    constexpr SDL_WindowFlags sdl_window_flags = SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_MAXIMIZED | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    state->window = ASSERT_VAL(SDL_CreateWindow(title.c_str(), 1280, 720, sdl_window_flags) != nullptr, "Failed to create window", SDL_GetError());

    state->gl_context = ASSERT_VAL(SDL_GL_CreateContext(state->window) != nullptr, "Failed to create OpenGL context for window", SDL_GetError());
    ASSERT(SDL_GL_MakeCurrent(state->window, state->gl_context), "Failed to set OpenGL context", SDL_GetError());
    ASSERT(SDL_GL_SetSwapInterval(1), "Failed to enable vsync", SDL_GetError()); // Enable vsync

    ASSERT(SDL_ShowWindow(state->window), "Failed to show the main window", SDL_GetError());

    onWindow();

    // Setup Dear ImGui context
    ASSERT(IMGUI_CHECKVERSION(), "Failed imgui version check");
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImPlot3D::CreateContext();

    auto& io = ImGui::GetIO();
    // Backend
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    // Docking
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    // Viewport
    io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;
    // Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    // Gamepad
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;

    io.ConfigDpiScaleFonts = true;
    io.ConfigDpiScaleViewports = true;

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    // ImGui::StyleColorsLight();

    // Setup Platform/Renderer backends
    ASSERT(ImGui_ImplSDL3_InitForOpenGL(state->window, state->gl_context), "Failed to initialize SDL3 for imgui");
    ASSERT(ImGui_ImplOpenGL3_Init(nullptr), "Failed to initialize OpenGL for imgui");

    // Setup Font
    io.Fonts->Clear();

    auto font_config = ImFontConfig();
    strcpy(font_config.Name, "Roboto");
    // font_cfg.PixelSnapH = true;
    font_config.OversampleH = 2;
    font_config.OversampleV = 2;
    font_config.FontDataOwnedByAtlas = false; // do not deallocate at the end of the program

    io.Fonts->AddFontFromMemoryTTF(
        Roboto_Regular_ttf,
        Roboto_Regular_ttf_len,
        std::round(16),
        &font_config
    );

    return 0;
}

void ImApplication::frame() const {
    // Poll and handle events (inputs, window resize, etc.)
    SDL_Event event;
    if (SDL_WaitEventTimeout(&event, 1)) {
        do {
            if (event.type == SDL_EVENT_QUIT)
                state->done = true;

            if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED && event.window.windowID == SDL_GetWindowID(state->window))
                state->done = true;

            ImGui_ImplSDL3_ProcessEvent(&event);
        } while (SDL_PollEvent(&event));
    }

    // Start the Dear ImGui frame
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
}

void ImApplication::render() const {
    ImGui::Render();
    glViewport(0, 0, 800, 600);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    if ((ImGui::GetIO().ConfigFlags & ImGuiConfigFlags_ViewportsEnable) != 0) {
        // backup current window & context to restore them later
        const auto previous_window = ASSERT_VAL(SDL_GL_GetCurrentWindow() != nullptr, "Failed to get current window", SDL_GetError());
        const auto previous_context = ASSERT_VAL(SDL_GL_GetCurrentContext() != nullptr, "Failed to get current OpenGL context", SDL_GetError());

        ImGui::UpdatePlatformWindows();
        ImGui::RenderPlatformWindowsDefault();

        ASSERT(SDL_GL_MakeCurrent(previous_window, previous_context), "Failed to restore OpenGL context", SDL_GetError());
    }

    ASSERT(SDL_GL_SwapWindow(state->window), "Failed to swap window", SDL_GetError());
}

void ImApplication::quit() const {
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL3_Shutdown();

    ImPlot3D::DestroyContext();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    ASSERT(SDL_GL_DestroyContext(state->gl_context), "Failed to destroy OpenGL context", SDL_GetError());
    SDL_DestroyWindow(state->window);
    SDL_Quit();
}
