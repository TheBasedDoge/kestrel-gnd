# Pruned-symbol gate (run99): deleted features stay deleted
# completely - menu, model, controls, code paths, headers,
# tests, settings keys, command handlers. Reserved wire codes
# and rollback tombstones are the only allowed remnants, listed
# explicitly below. Run by ctest as `pruned_symbols`, or by hand:
#
#   cmake -DSRC=<source dir> -P tools/check_pruned.cmake
get_filename_component(SRC "${SRC}" ABSOLUTE)

# Forbidden in live code (comment-only lines are history, not
# code paths, and are skipped).
set(forbidden
    "air_logs"
    "AirLogs"
    "set_logs"
    "trap_grace"
    "kMaxClampTicks"
    "kMaxFreezeCycles"
    "freeze_cycles_"
    "set_commit_lead_us"
    "commit_lead_us_"
    "kestrel-beamrace"
    "kestrel-screenlock"
    "cam_lock_control"
    "cam_lock"
    "set_camera_lock"
    "estimator_mode"
    "set_estimator_mode"
    "\"cam_lock\""
    "\"commit_lead\""
    "span_target_us"
    "set_span_target"
    "set_cam_lock"
    "safety_latch"
    "kSafetyLatch"
    "BufferRecorder"
    "buffer_recorder"
    "buffer_stats"
    "sequential-strip"
    "sequential fallback"
    "dvr_buffer_hud")

# Explicit allowlist: rollback tombstones and reserved wire
# codes. Anything else matching a forbidden pattern fails.
#   - app/ascent_main.cpp kScrub list: pruned settings keys are
#     removed from the settings file at startup.
#   - base/prune88.hpp + display/settings.hpp tombstone keys
#     (span_target/phase_auto/front_phase/slack_floor_us=6000)
#     rewritten so rollback cannot resurrect deleted pricing.
#   - radio/ar8030_sky.hpp reserved wire codes 0x47/0x48.
# Lines matching these in any file are tombstones, not code
# paths: the startup key scrub, prune88 rewrite fields, and
# tombstone setting declarations.
set(allow_line_regexes
    "kScrub"
    "commit_lead_us.,.span_target"
    "s\\.(phase_auto|span_target|front_phase)"
    "r\\.value\\.(phase_auto|span_target|front_phase)"
    "rw\\(.(phase_auto|span_target|front_phase)"
    "int (phase_auto|span_target|front_phase) = 0"
    "count\\(s\\.(phase_auto|span_target|front_phase)"
    "Setting<int> (span_target|phase_auto|front_phase|slack_floor_us)"
    "estimator_mode.,.ar8030_binning_filter")

file(GLOB_RECURSE sources RELATIVE "${SRC}"
    "${SRC}/app/*.cpp" "${SRC}/app/*.hpp"
    "${SRC}/base/*.cpp" "${SRC}/base/*.hpp"
    "${SRC}/display/*.cpp" "${SRC}/display/*.hpp"
    "${SRC}/hal/*.cpp" "${SRC}/hal/*.hpp"
    "${SRC}/hud/*.cpp" "${SRC}/hud/*.hpp"
    "${SRC}/radio/*.cpp" "${SRC}/radio/*.hpp"
    "${SRC}/system/*.cpp" "${SRC}/system/*.hpp"
    "${SRC}/platform/*.cpp" "${SRC}/platform/*.hpp"
    "${SRC}/dvr/*.cpp" "${SRC}/dvr/*.hpp")

set(hits 0)
foreach(f IN LISTS sources)
    file(STRINGS "${SRC}/${f}" lines)
    set(lineno 0)
    foreach(line IN LISTS lines)
        math(EXPR lineno "${lineno} + 1")
        # Skip comment-only lines (history, not a code path).
        if(line MATCHES "^[ \t]*//")
            continue()
        endif()
        set(_allowed FALSE)
        foreach(rx IN LISTS allow_line_regexes)
            if(line MATCHES "${rx}")
                set(_allowed TRUE)
            endif()
        endforeach()
        if(_allowed)
            continue()
        endif()
        foreach(pat IN LISTS forbidden)
            if(line MATCHES "${pat}")
                message(SEND_ERROR
                    "pruned symbol '${pat}' in ${f}:${lineno}: ${line}")
                math(EXPR hits "${hits} + 1")
            endif()
        endforeach()
    endforeach()
endforeach()

if(hits EQUAL 0)
    message(STATUS "pruned symbols: none in live code (tombstones allowlisted)")
endif()
