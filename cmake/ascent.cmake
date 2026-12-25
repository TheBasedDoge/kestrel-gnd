# Native Ascent: no vendor daemon, EGL/GBM, FFmpeg or Rockchip dependencies.
option(KESTREL_TESTS "Build unit tests" OFF)
option(KESTREL_GATE_TESTS_ONLY "Build only the Dec-13 delivery-gate tests (host, no DRM/ar_libre)" OFF)
# Run104 R-L2: the checked-in air setting-domain header must match the
# descriptor it is generated from. Point this at a kestrel-air checkout
# to wire the regen --check into ctest; unset is said loud at configure
# time, never a silent skip.
set(KESTREL_AIR_DIR "" CACHE PATH "kestrel-air checkout for the setting-domain regen check")
function(kestrel_regen_check)
    if(KESTREL_AIR_DIR)
        add_test(NAME setting_domains_regen
            COMMAND python3 ${PROJECT_SOURCE_DIR}/tools/gen_setting_domains.py
                    --check --out ${KESTREL_AIR_DIR}/src/setting_domains_air.h)
    else()
        message(STATUS "WARNING: KESTREL_AIR_DIR unset - setting-domain regen check NOT wired (air header unchecked against descriptors)")
    endif()
endfunction()

# Run99 gate mechanism: the Dec-13 delivery-gate tests live in
# the Ascent shipping path, not only the legacy CMake path,
# and are host-runnable without the native SDK:
#   cmake -DKESTREL_HAL=ar9311 -DKESTREL_TESTS=ON \
#         -DKESTREL_GATE_TESTS_ONLY=ON ..
#   ctest
# Deleted features' test targets stay deleted (their sources
# went with them; referencing them broke Ascent configure).
function(kestrel_gate_tests)
    if(NOT TARGET pi_mutex_test)
        add_executable(pi_mutex_test tools/test/pi_mutex_test.cpp)
        target_include_directories(pi_mutex_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(pi_mutex_test PRIVATE pthread)
        add_test(NAME pi_mutex_test COMMAND pi_mutex_test)
        set_tests_properties(pi_mutex_test PROPERTIES SKIP_RETURN_CODE 77 RUN_SERIAL TRUE)
    endif()
    foreach(gate_test tear_fallback_test prune88_test
            late_fraction_test late_target_test run92_gate_test
            run98_gate_test run99_gate_test run100_gate_test run101_gate_test run102_gate_test run103_gate_test strip_phase_test
            capture_fit_test air_lsq_test thermal_soak_test
            late_strip_test decode_defer_test panel_period_test
            clock_lock_test pacing_stats_test setting_descriptors_test
            overlap_echo_test tear_hold_test link_fallback_test)
        if(NOT TARGET ${gate_test})
            # setting_descriptors_test drives Model::post/save/link,
            # so it carries model+settings sources (no kg_radio).
            set(gate_sources tools/test/${gate_test}.cpp)
            if(gate_test STREQUAL setting_descriptors_test)
                list(APPEND gate_sources radio/model.cpp base/settings.cpp)
            endif()
            add_executable(${gate_test} ${gate_sources})
            target_include_directories(${gate_test} PRIVATE ${PROJECT_SOURCE_DIR})
            target_compile_definitions(${gate_test} PRIVATE KESTREL_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
            target_link_libraries(${gate_test} PRIVATE pthread)
            add_test(NAME ${gate_test} COMMAND ${gate_test})
        endif()
    endforeach()
    if(NOT TARGET settings_test)
        add_executable(settings_test tools/test/settings_test.cpp base/settings.cpp)
        target_include_directories(settings_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(settings_test PRIVATE pthread)
        add_test(NAME settings_test COMMAND settings_test)
    endif()
    # Wiring tests (audit L7): menu/model/radio composition, host-
    # runnable with explicit sources - no LVGL/DRM/ar_libre. These
    # are where commanded!=running and held-loud regressions live,
    # so the gate-only list must not exclude them. run102/run103
    # gate tests are in the foreach above.
    set(_hud_core hud/lvgl/model.cpp hud/lvgl/controller.cpp
        hud/lvgl/hud_data.cpp hud/lvgl/preferences.cpp
        hud/lvgl/receiver_controls.cpp hud/hud_theme.cpp
        base/settings.cpp)
    if(NOT TARGET receiver_controls_test)
        add_executable(receiver_controls_test
            hud/lvgl/receiver_controls_tests.cpp ${_hud_core})
        target_include_directories(receiver_controls_test PRIVATE
            ${PROJECT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/hud/lvgl)
        target_link_libraries(receiver_controls_test PRIVATE pthread)
        add_test(NAME receiver_controls_test COMMAND receiver_controls_test)
    endif()
    if(NOT TARGET ascent_menu_test)
        add_executable(ascent_menu_test tools/test/ascent_menu_test.cpp
            ${_hud_core} region/zones.cpp region/zones_data.cpp
            region/fpv_rules.cpp)
        target_include_directories(ascent_menu_test PRIVATE
            ${PROJECT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/hud/lvgl)
        target_link_libraries(ascent_menu_test PRIVATE pthread)
        add_test(NAME ascent_menu_test COMMAND ascent_menu_test)
    endif()
    if(NOT TARGET model_test)
        add_executable(model_test tools/test/model_test.cpp
            radio/model.cpp radio/streams.cpp radio/air_imu.cpp
            base/settings.cpp)
        target_include_directories(model_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(model_test PRIVATE pthread)
        add_test(NAME model_test COMMAND model_test)
    endif()
    # The whole radio link on a stand-in for ar_libre's library
    # (tools/test/fake_bb.hpp): which unit is on it, and what it is sent.
    # Explicit sources as above - the library, DRM and the panel are not
    # reached.
    set(_radio_link radio/ar8030_link.cpp radio/ar8030_link_bb.cpp
        radio/ar8030_link_bind.cpp radio/ar8030_link_air.cpp
        radio/ar8030_link_rf.cpp radio/ar8030_link_stats.cpp
        radio/ar8030_link_video.cpp radio/bb_watchdog.cpp
        radio/bb_sdk_shim.cpp radio/ar8030_sky.cpp radio/model.cpp
        radio/air_imu.cpp radio/streams.cpp radio/video_out.cpp
        radio/strip_video.cpp region/zones.cpp region/zones_data.cpp
        region/fpv_rules.cpp utils/Queue.cpp utils/Msg.cpp
        base/settings.cpp base/shell.cpp base/frame_log.cpp
        base/video_pool.cpp base/scheduling_helper.cpp base/prof.cpp
        base/sd_log.cpp base/air_log.cpp base/ltrace.cpp base/restart.cpp
        base/frame_mode.cpp hal/wifi_ap.cpp)
    if(NOT TARGET reconnect_test)
        add_executable(reconnect_test tools/test/reconnect_test.cpp
            ${_radio_link})
        target_include_directories(reconnect_test PRIVATE
            ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
        target_link_libraries(reconnect_test PRIVATE pthread dl)
        add_test(NAME reconnect COMMAND reconnect_test)
    endif()
    if(NOT TARGET radio_frame_test)
        add_executable(radio_frame_test tools/test/radio_frame_test.cpp
            ${_radio_link})
        target_include_directories(radio_frame_test PRIVATE
            ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
        target_link_libraries(radio_frame_test PRIVATE pthread dl)
        add_test(NAME radio_frame COMMAND radio_frame_test)
    endif()
    if(NOT TARGET native_pairing_test)
        add_executable(native_pairing_test tools/test/native_pairing_test.cpp
            base/settings.cpp)
        target_include_directories(native_pairing_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(native_pairing_test PRIVATE pthread)
        add_test(NAME native_pairing COMMAND native_pairing_test)
    endif()
    if(NOT TARGET dvr_mode_test)
        add_executable(dvr_mode_test tools/test/dvr_mode_test.cpp)
        target_include_directories(dvr_mode_test PRIVATE ${PROJECT_SOURCE_DIR})
        add_test(NAME dvr_mode_test COMMAND dvr_mode_test)
    endif()
    if(NOT TARGET sky_modes_test)
        add_executable(sky_modes_test tools/test/sky_modes_test.cpp
            radio/ar8030_sky.cpp)
        target_include_directories(sky_modes_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(sky_modes_test PRIVATE pthread)
        add_test(NAME sky_modes_test COMMAND sky_modes_test)
    endif()
    if(NOT TARGET start_code_test)
        add_executable(start_code_test tools/test/start_code_test.cpp)
        target_include_directories(start_code_test PRIVATE ${PROJECT_SOURCE_DIR})
        add_test(NAME start_code_test COMMAND start_code_test)
    endif()
    # Run104 R-L7: the evidence channel's own test belongs in the
    # gate, not only the legacy path. Explicit sources, as there.
    if(NOT TARGET sd_log_test)
        add_executable(sd_log_test base/sd_log.cpp tools/test/sd_log_test.cpp)
        target_include_directories(sd_log_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(sd_log_test PRIVATE pthread)
        add_test(NAME sd_log_test COMMAND sd_log_test)
    endif()
    # Run110: the air log stream's pure core + writer, same
    # explicit-source gate shape as sd_log_test.
    if(NOT TARGET air_log_test)
        add_executable(air_log_test base/air_log.cpp base/sd_log.cpp
            tools/test/air_log_test.cpp)
        target_include_directories(air_log_test PRIVATE ${PROJECT_SOURCE_DIR})
        target_link_libraries(air_log_test PRIVATE pthread)
        add_test(NAME air_log_test COMMAND air_log_test)
    endif()
    kestrel_regen_check()
    add_test(NAME settings_keys COMMAND ${CMAKE_COMMAND}
        -DSRC=${PROJECT_SOURCE_DIR}
        -P ${PROJECT_SOURCE_DIR}/tools/check_settings.cmake)
    add_test(NAME pruned_symbols COMMAND ${CMAKE_COMMAND}
        -DSRC=${PROJECT_SOURCE_DIR}
        -P ${PROJECT_SOURCE_DIR}/tools/check_pruned.cmake)
    # The pruned check must actually fail on every planted
    # symbol (and pass clean/allowlisted trees), or it is theatre.
    add_test(NAME pruned_symbols_selftest COMMAND ${CMAKE_COMMAND}
        -DSRC=${PROJECT_SOURCE_DIR} -DPRUNED_SELFTEST=ON
        -P ${PROJECT_SOURCE_DIR}/tools/check_pruned.cmake)
endfunction()

if(KESTREL_GATE_TESTS_ONLY)
    enable_testing()
    kestrel_gate_tests()
    return()
endif()
if(KESTREL_TESTS)
    add_executable(stream_recorder_test tools/test/stream_recorder_test.cpp)
    target_link_libraries(stream_recorder_test PRIVATE kg_dvr)
    add_test(NAME stream_recorder COMMAND stream_recorder_test)
    enable_testing()
endif()
include_directories("${PROJECT_SOURCE_DIR}" "${PROJECT_BINARY_DIR}")
find_path(DRM_UAPI_INCLUDE_DIR drm.h PATH_SUFFIXES libdrm drm)
find_library(AR8030_LIB NAMES ar8030_client)
if(NOT DRM_UAPI_INCLUDE_DIR OR NOT AR8030_LIB)
    message(FATAL_ERROR "Native Ascent needs DRM_UAPI_INCLUDE_DIR and AR8030_LIB (ar_libre)")
endif()
add_library(kg_base STATIC utils/Queue.cpp utils/Msg.cpp base/settings.cpp base/shell.cpp base/frame_log.cpp base/video_pool.cpp
    base/scheduling_helper.cpp base/prof.cpp base/sd_log.cpp base/air_log.cpp base/ltrace.cpp base/restart.cpp base/frame_mode.cpp)
target_link_libraries(kg_base PUBLIC pthread m)
add_library(kg_bsp STATIC bsp/board.cpp ${KESTREL_BOARD_SRC})
add_library(kg_hal STATIC hal/v4l2/vdec_v4l2.cpp hal/source_decoder.cpp hal/wifi_ap.cpp
    hal/artosyn/ge2d_compositor.cpp hal/artosyn/wave5_strips.cpp)
target_include_directories(kg_hal PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
target_link_libraries(kg_hal PUBLIC kg_base)
add_library(kg_region STATIC region/zones.cpp region/zones_data.cpp region/fpv_rules.cpp)
target_link_libraries(kg_region PUBLIC kg_base)
add_library(kg_motion STATIC motion/imu_stream.cpp motion/imu_reader.cpp)
target_link_libraries(kg_motion PUBLIC kg_base)
add_library(kg_msp STATIC msp/msp_osd.cpp msp/msp_telem.cpp)
target_link_libraries(kg_msp PUBLIC kg_motion)
add_library(kg_radio STATIC radio/ar8030_link.cpp radio/ar8030_link_bb.cpp radio/ar8030_link_bind.cpp
    radio/ar8030_link_air.cpp radio/ar8030_link_rf.cpp radio/ar8030_link_stats.cpp radio/ar8030_link_video.cpp
    radio/bb_watchdog.cpp radio/ar8030_sky.cpp radio/model.cpp radio/air_imu.cpp radio/streams.cpp radio/video_out.cpp
    radio/strip_video.cpp)
target_link_libraries(kg_radio PUBLIC kg_hal kg_region "${AR8030_LIB}" dl)
add_library(kg_display STATIC display/ar9311_screen.cpp)
target_include_directories(kg_display PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
target_link_libraries(kg_display PUBLIC kg_hal)
add_library(kg_platform STATIC ${KESTREL_PLATFORM_SRC} ${KESTREL_PANEL_SRC} platform/status_led.cpp platform/backlight.cpp)
target_link_libraries(kg_platform PUBLIC kg_display kg_bsp)
add_executable(ascent-planes-probe tools/test/ascent_planes_probe.cpp)
target_link_libraries(ascent-planes-probe PRIVATE kg_display kg_hal)
add_executable(ascent-export-probe tools/test/ascent_export_probe.cpp)
target_include_directories(ascent-export-probe PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
target_link_libraries(ascent-export-probe PRIVATE kg_hal)
add_subdirectory(hud/lvgl)
add_library(kg_dvr STATIC dvr/export_job.cpp dvr/export_source.cpp dvr/telemetry_track.cpp dvr/thumbnails.cpp dvr/stream_recorder.cpp dvr/stream_player.cpp dvr/dvr_sink.cpp dvr/dvr_strip_sink.cpp dvr/hevc_repair.cpp dvr/writer.cpp dvr/mp4.cpp dvr/dvr_library.cpp
    dvr/dvr_recover.cpp)
# kg_dvr uses kg_hal's compositor and the DRM uapi headers its
# DMA surfaces name.
target_include_directories(kg_dvr PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
target_link_libraries(kg_dvr PUBLIC kg_hal)
add_executable(kestrel-export app/ascent_export.cpp)
target_include_directories(kestrel-export PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
target_link_libraries(kestrel-export PRIVATE kg_hal kg_lvgl_view kg_dvr)
add_executable(kestrel-gnd app/ascent_main.cpp radio/bb_sdk_shim.cpp)
target_link_libraries(kestrel-gnd PRIVATE kg_platform kg_radio kg_lvgl_view kg_dvr kg_msp kg_version)
# The native ar_libre API is intentionally linked, including optional fast-path
# symbols when packaged as a static archive; no SDK runtime interposition needed.
target_link_options(kestrel-gnd PRIVATE -Wl,-u,arlink_version)
add_dependencies(kestrel-gnd kestrel-hud kestrel-hud-vector kestrel-export)
install(TARGETS kestrel-gnd kestrel-export kestrel-hud kestrel-hud-vector RUNTIME DESTINATION bin)
if(KESTREL_TESTS)
    add_executable(portable_spawn_test tools/test/portable_spawn_test.cpp base/shell.cpp)
    target_include_directories(portable_spawn_test PRIVATE "${PROJECT_SOURCE_DIR}")
    target_compile_definitions(portable_spawn_test PRIVATE KESTREL_TEST_PORTABLE_SPAWN=1)
    add_test(NAME portable_spawn COMMAND portable_spawn_test)
    add_executable(ar8030_policy_test tools/test/ar8030_policy_test.cpp)
    target_link_libraries(ar8030_policy_test PRIVATE kg_base)
    add_test(NAME ar8030_policy COMMAND ar8030_policy_test)
    # The whole radio link on a stand-in for ar_libre's library (fake_bb.hpp).
    add_executable(reconnect_test tools/test/reconnect_test.cpp radio/bb_sdk_shim.cpp)
    target_link_libraries(reconnect_test PRIVATE kg_radio)
    add_test(NAME reconnect COMMAND reconnect_test)
    add_executable(radio_frame_test tools/test/radio_frame_test.cpp radio/bb_sdk_shim.cpp)
    target_link_libraries(radio_frame_test PRIVATE kg_radio)
    add_test(NAME radio_frame COMMAND radio_frame_test)
    add_executable(native_pairing_test tools/test/native_pairing_test.cpp)
    target_link_libraries(native_pairing_test PRIVATE kg_base)
    add_test(NAME native_pairing COMMAND native_pairing_test)
    add_executable(export_test tools/test/export_test.cpp)
    target_link_libraries(export_test PRIVATE kg_dvr)
    add_test(NAME export COMMAND export_test)
    add_executable(telemetry_track_test tools/test/telemetry_track_test.cpp)
    target_link_libraries(telemetry_track_test PRIVATE kg_dvr)
    add_test(NAME telemetry_track COMMAND telemetry_track_test)
    add_executable(thumbnails_test tools/test/thumbnails_test.cpp)
    target_link_libraries(thumbnails_test PRIVATE kg_dvr)
    add_test(NAME thumbnails COMMAND thumbnails_test)
    add_executable(stream_player_test tools/test/stream_player_test.cpp)
    target_link_libraries(stream_player_test PRIVATE kg_dvr)
    add_test(NAME stream_player COMMAND stream_player_test)
    add_executable(source_decoder_test tools/test/source_decoder_test.cpp)
    target_link_libraries(source_decoder_test PRIVATE kg_hal)
    add_test(NAME source_decoder COMMAND source_decoder_test)
    add_executable(sky_modes_test tools/test/sky_modes_test.cpp radio/ar8030_sky.cpp)
    add_test(NAME sky_modes COMMAND sky_modes_test)
    add_executable(ascent_menu_test tools/test/ascent_menu_test.cpp)
    target_link_libraries(ascent_menu_test PRIVATE kg_lvgl_core kg_region)
    add_test(NAME ascent_menu COMMAND ascent_menu_test)
    add_executable(zones_location_test tools/test/zones_location_test.cpp)
    target_link_libraries(zones_location_test PRIVATE kg_region)
    add_test(NAME zones_location COMMAND zones_location_test)
    foreach(msp_test msp_telem_test msp_osd_hide_test msp_osd_lq_test)
        add_executable(${msp_test} tools/test/${msp_test}.cpp)
        target_link_libraries(${msp_test} PRIVATE kg_msp)
        add_test(NAME ${msp_test} COMMAND ${msp_test})
    endforeach()
    file(WRITE "${PROJECT_BINARY_DIR}/layers.txt"
        "utils: utils |\nbase: base | utils\nsystem: system | base\nhal: hal | base\n"
        "bsp: bsp | base\nregion: region | base\nrender: render | base\n"
        "radio: radio | hal region system\ndisplay: display | hal\n"
        "platform: platform | hal bsp render display\nhud: hud/lvgl | render system\n"
        "motion: motion | system\nmsp: msp | motion\n"
        "dvr: dvr | platform hal system\napp: app | platform radio hud region dvr msp\n")
    add_test(NAME layers COMMAND ${CMAKE_COMMAND} -DSRC=${PROJECT_SOURCE_DIR}
        -DLAYERS=${PROJECT_BINARY_DIR}/layers.txt -DNM=${CMAKE_NM} -DLIBDIR=${PROJECT_BINARY_DIR}
        -P ${PROJECT_SOURCE_DIR}/tools/check_layers.cmake)
    add_executable(mode_trial_test tools/test/mode_trial_test.cpp)
    target_include_directories(mode_trial_test PRIVATE "${DRM_UAPI_INCLUDE_DIR}")
    add_test(NAME mode_trial COMMAND mode_trial_test)
    add_executable(ui_damage_test tools/test/damage_test.cpp)
    add_test(NAME ui_damage COMMAND ui_damage_test)
    add_executable(wave5_strips_test tools/test/wave5_strips_test.cpp)
    target_link_libraries(wave5_strips_test PRIVATE kg_hal)
    add_test(NAME wave5_strips COMMAND wave5_strips_test)
    add_executable(dvr_mode_test tools/test/dvr_mode_test.cpp)
    add_test(NAME dvr_mode COMMAND dvr_mode_test)
    add_executable(ge2d_compositor_test tools/test/ge2d_compositor_test.cpp)
    target_link_libraries(ge2d_compositor_test PRIVATE kg_hal)
    add_test(NAME ge2d_compositor COMMAND ge2d_compositor_test)
    add_executable(video_pool_test tools/test/video_pool_test.cpp)
    target_link_libraries(video_pool_test PRIVATE kg_base)
    add_test(NAME video_pool COMMAND video_pool_test)
    add_executable(v4l2_queue_test tools/test/v4l2_queue_test.cpp)
    target_link_libraries(v4l2_queue_test PRIVATE kg_hal)
    add_test(NAME v4l2_queue COMMAND v4l2_queue_test)
    add_executable(ascent_panel_test tools/test/ascent_panel_test.cpp)
    add_test(NAME ascent_panel COMMAND ascent_panel_test)
    add_executable(clock_lock_test tools/test/clock_lock_test.cpp)
    target_include_directories(clock_lock_test PRIVATE ${PROJECT_SOURCE_DIR})
    add_test(NAME clock_lock COMMAND clock_lock_test)
    add_executable(link_fallback_test tools/test/link_fallback_test.cpp)
    target_include_directories(link_fallback_test PRIVATE ${PROJECT_SOURCE_DIR})
    add_test(NAME link_fallback COMMAND link_fallback_test)
    add_executable(pacing_stats_test tools/test/pacing_stats_test.cpp)
    target_include_directories(pacing_stats_test PRIVATE ${PROJECT_SOURCE_DIR})
    add_test(NAME pacing_stats COMMAND pacing_stats_test)
    kestrel_gate_tests()
endif()

if(KESTREL_TESTS)
    add_executable(status_led_test tools/test/status_led_test.cpp platform/status_led.cpp)
    target_link_libraries(status_led_test PRIVATE pthread)
    add_test(NAME status_led COMMAND status_led_test)
    add_executable(backlight_test tools/test/backlight_test.cpp platform/backlight.cpp)
    add_test(NAME backlight COMMAND backlight_test)
endif()
