add_library(halpp_emulated STATIC
    "${CMAKE_CURRENT_SOURCE_DIR}/halpp/display/display.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/halpp/system/power_management.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../src/halpp/system/power_state_observer.cpp"
)

# Emulated headers take precedence over hardware headers in ../src
target_include_directories(halpp_emulated PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../src"
)

target_link_libraries(halpp_emulated PUBLIC
    espbase_emulated
)
