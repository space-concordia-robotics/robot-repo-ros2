include(FetchContent)

FetchContent_Declare(
        stb
        GIT_REPOSITORY https://github.com/nothings/stb.git
        GIT_TAG 21866938dc8288aec83f31bb02e655a0d3847cd7 # 2026-12-11
        GIT_PROGRESS TRUE
)

FetchContent_MakeAvailable(stb)

add_library(stb INTERFACE ${stb_SOURCE_DIR})

target_include_directories(stb INTERFACE ${stb_SOURCE_DIR})
