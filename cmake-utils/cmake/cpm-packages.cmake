function(CPMAddFmt)
    CPMAddPackage(
            NAME fmt
            GIT_REPOSITORY "https://github.com/fmtlib/fmt.git"
            VERSION "12.2.0"
            GIT_TAG "12.2.0" # fmt does not prefix tags with v
            GIT_PROGRESS TRUE
    )
endfunction()

function(CPMAddMagicEnum)
    CPMAddPackage(
            NAME magic_enum
            GIT_REPOSITORY "https://github.com/Neargye/magic_enum.git"
            VERSION "0.9.8"
            GIT_PROGRESS TRUE
    )
endfunction()

function(CPMAddLibassert)
    CPMAddFmt()
    CPMAddMagicEnum()

    set(LIBASSERT_USE_MAGIC_ENUM ON)
    set(LIBASSERT_USE_EXTERNAL_MAGIC_ENUM ON)
    set(CMAKE_SKIP_INSTALL_RULES ON)

    CPMAddPackage(
            NAME libassert
            GIT_REPOSITORY "https://github.com/jeremy-rifkin/libassert.git"
            VERSION "2.2.1"
            GIT_PROGRESS TRUE
    )
    target_compile_definitions(libassert-lib PUBLIC LIBASSERT_USE_FMT)
endfunction()
