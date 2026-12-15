# Pruned-symbol gate: deleted features stay deleted completely -
# menu, model, controls, code paths, headers, tests, settings
# keys, command handlers, AND comments/help (stale prose naming a
# deleted feature as live is how commanded!=running hides).
# Whole tree, all text extensions, excluding third_party/ and
# .git/. Reserved wire codes, rollback tombstones, the startup
# key scrub, log-field names, absence-asserting tests, and the
# two explicitly gated remnants below are the only allowed
# mentions, allowlisted by exact file+term: the same term in any
# other file fails. Run by ctest as `pruned_symbols`, or by hand:
#
#   cmake -DSRC=<source dir> -P tools/check_pruned.cmake
#   cmake -DSRC=<source dir> -DPRUNED_SELFTEST=ON -P tools/check_pruned.cmake
#
# The selftest plants every forbidden term (plus .md/.py/.cmake
# plants, a clean tree, allowlist-exactness, and the fixture
# tree) and proves the gate goes red on each - or it is theatre.
if(POLICY CMP0057)
    cmake_policy(SET CMP0057 NEW)
endif()
get_filename_component(SRC "${SRC}" ABSOLUTE)

# Forbidden terms: id -> regex, literal needles (fast prefilter),
# and a planted sample for the selftest.
set(forbidden_ids
    camera_lock span_target phase_auto front_phase slack_floor
    commit_lead estimator_mode genlock buffer binned544 debug540
    fast_encode strip_profile safety_latch misc)
set(forbidden_camera_lock_regex "Camera Lock|cam_lock|camera_lock|camera-lock|CameraLock")
set(forbidden_camera_lock_needles "Camera Lock" "cam_lock" "camera_lock" "camera-lock" "CameraLock")
set(forbidden_camera_lock_sample "// Camera Lock must be OFF")
set(forbidden_span_target_regex "Span Target|span_target|span-target|SpanTarget")
set(forbidden_span_target_needles "Span Target" "span_target" "span-target" "SpanTarget")
set(forbidden_span_target_sample "// Span Target pricing")
set(forbidden_phase_auto_regex "phase_auto|phase-auto|Phase AUTO")
set(forbidden_phase_auto_needles "phase_auto" "phase-auto" "Phase AUTO")
set(forbidden_phase_auto_sample "int phase_auto;")
set(forbidden_front_phase_regex "front_phase")
set(forbidden_front_phase_needles "front_phase")
set(forbidden_front_phase_sample "int front_phase;")
set(forbidden_slack_floor_regex "slack_floor")
set(forbidden_slack_floor_needles "slack_floor")
set(forbidden_slack_floor_sample "int slack_floor_us;")
set(forbidden_commit_lead_regex "commit_lead")
set(forbidden_commit_lead_needles "commit_lead")
set(forbidden_commit_lead_sample "int commit_lead_us;")
set(forbidden_estimator_mode_regex "estimator_mode")
set(forbidden_estimator_mode_needles "estimator_mode")
set(forbidden_estimator_mode_sample "int estimator_mode;")
set(forbidden_genlock_regex "[Gg]enlock|tdd_phase")
set(forbidden_genlock_needles "genlock" "Genlock" "tdd_phase")
set(forbidden_genlock_sample "int genlock;")
# BUFFER the deleted DVR mode (whole word), not BUFFER_SIZE etc.
set(forbidden_buffer_regex "(^|[^A-Za-z0-9_])BUFFER([^A-Za-z0-9_]|$)|BufferRecorder|buffer_recorder|buffer_stats|dvr_buffer")
set(forbidden_buffer_needles "BUFFER" "BufferRecorder" "buffer_recorder" "buffer_stats" "dvr_buffer")
set(forbidden_buffer_sample "// BUFFER recording mode")
set(forbidden_binned544_regex "binned544|Binned 544|BINNED544")
set(forbidden_binned544_needles "binned544" "Binned 544" "BINNED544")
set(forbidden_binned544_sample "int binned544;")
set(forbidden_debug540_regex "debug540|Debug540|DEBUG540")
set(forbidden_debug540_needles "debug540" "Debug540" "DEBUG540")
set(forbidden_debug540_sample "int debug540;")
set(forbidden_fast_encode_regex "FastEncode|fast_encode|fast-encode|Fast Encode")
set(forbidden_fast_encode_needles "FastEncode" "fast_encode" "fast-encode" "Fast Encode")
set(forbidden_fast_encode_sample "// Fast Encode profile")
set(forbidden_strip_profile_regex "StripProfile|strip_profile|strip-profile|Strip Profile")
set(forbidden_strip_profile_needles "StripProfile" "strip_profile" "strip-profile" "Strip Profile")
set(forbidden_strip_profile_sample "// Strip Profile MILD")
set(forbidden_safety_latch_regex "safety_latch|safety latch|kSafetyLatch")
set(forbidden_safety_latch_needles "safety_latch" "safety latch" "kSafetyLatch")
set(forbidden_safety_latch_sample "// safety latch kicks target back")
set(forbidden_misc_regex "air_logs|AirLogs|set_logs|trap_grace|kMaxClampTicks|kMaxFreezeCycles|freeze_cycles_|kestrel-beamrace|kestrel-screenlock|sequential-strip|sequential fallback")
set(forbidden_misc_needles "air_logs" "AirLogs" "set_logs" "trap_grace" "kMaxClampTicks" "kMaxFreezeCycles" "freeze_cycles_" "kestrel-beamrace" "kestrel-screenlock" "sequential-strip" "sequential fallback")
set(forbidden_misc_sample "bool air_logs;")

# Allowlist, exact file+term. Three groups, each with its expiry:
#
# A. Tombstones / scrub / reserved / log names / absence tests.
#    app/ascent_main.cpp: prune88 rewrite fields, kScrub key list,
#    slack-floor tombstone write, stored-mode migration log, and
#    link-up log fields naming deleted things as deleted (log
#    keys unchanged). base/prune88.hpp + display/settings.hpp +
#    dvr/settings.hpp: tombstone declarations/rewrites a rollback
#    build reads as standard. display/ar9311_screen.cpp: screen-
#    lock/beam-target log fields (genlock/span-target/phase-auto
#    read "off"/"deleted"; renaming log fields is a separate
#    batched change with an old->new map). radio/ar8030_sky.hpp
#    genlock: reserved wire codes 0x47/0x48 comment. Tests named
#    here assert absence or feed tombstone fixtures - they must
#    name the term to prove it is gone/rewritten.
#    Expiry: support window excludes pre-prune builds AND a
#    migration fixture boots clean; then delete group A whole.
set(allowlist_a
"app/ascent_main.cpp|binned544"
    "app/ascent_main.cpp|buffer"
    "app/ascent_main.cpp|camera_lock"
    "app/ascent_main.cpp|commit_lead"
    "app/ascent_main.cpp|debug540"
    "app/ascent_main.cpp|estimator_mode"
    "app/ascent_main.cpp|front_phase"
    "app/ascent_main.cpp|genlock"
    "app/ascent_main.cpp|phase_auto"
    "app/ascent_main.cpp|slack_floor"
    "app/ascent_main.cpp|span_target"
    "base/prune88.hpp|binned544"
    "base/prune88.hpp|debug540"
    "base/prune88.hpp|front_phase"
    "base/prune88.hpp|phase_auto"
    "base/prune88.hpp|slack_floor"
    "base/prune88.hpp|span_target"
    "display/ar9311_screen.cpp|genlock"
    "display/ar9311_screen.cpp|phase_auto"
    "display/ar9311_screen.cpp|span_target"
    "display/settings.hpp|front_phase"
    "display/settings.hpp|phase_auto"
    "display/settings.hpp|slack_floor"
    "display/settings.hpp|span_target"
    "dvr/settings.hpp|buffer"
    "hud/lvgl/receiver_controls_tests.cpp|fast_encode"
    "hud/lvgl/receiver_controls_tests.cpp|strip_profile"
    "hud/lvgl/tests.cpp|phase_auto"
    "radio/ar8030_sky.hpp|genlock"
    "tools/test/prune88_test.cpp|binned544"
    "tools/test/prune88_test.cpp|debug540"
    "tools/test/prune88_test.cpp|front_phase"
    "tools/test/prune88_test.cpp|phase_auto"
    "tools/test/prune88_test.cpp|slack_floor"
    "tools/test/prune88_test.cpp|span_target"
    "tools/test/run101_gate_test.cpp|slack_floor"
    "tools/test/run102_gate_test.cpp|buffer"
    "tools/test/run102_gate_test.cpp|misc")
# B. 88b send-stack (audit L3, delete-after-bench): capability-
#    gated binned/debug send paths retained so a paired old air
#    unit holding a nonstandard tuple is driven back to standard;
#    prune88 zeroes both and the keys are scrubbed at startup, so
#    nothing nonstandard can be commanded from this build. These
#    are NOT tombstones - they are live code with a named gate.
#    Expiry: flown standard air record + explicit support-window
#    declaration (pre-run97 air unsupported, both-flash pairing);
#    then delete the stack and this group whole. Any NEW file
#    naming either term fails until then.
set(allowlist_b
"hud/lvgl/receiver_controls_tests.cpp|binned544"
    "hud/lvgl/receiver_controls_tests.cpp|debug540"
    "radio/ar8030_config.hpp|binned544"
    "radio/ar8030_config.hpp|debug540"
    "radio/ar8030_link.cpp|binned544"
    "radio/ar8030_link.cpp|debug540"
    "radio/ar8030_link.hpp|binned544"
    "radio/ar8030_link.hpp|debug540"
    "radio/ar8030_link_air.cpp|binned544"
    "radio/ar8030_link_air.cpp|debug540"
    "radio/ar8030_link_video.cpp|binned544"
    "radio/ar8030_link_video.cpp|debug540"
    "radio/ar8030_sky.hpp|binned544"
    "radio/ar8030_sky.hpp|debug540"
    "radio/model.cpp|binned544"
    "radio/model.cpp|debug540"
    "radio/model.hpp|binned544"
    "radio/model.hpp|debug540"
    "radio/radio.hpp|binned544"
    "radio/radio.hpp|debug540"
    "radio/settings.hpp|binned544"
    "radio/settings.hpp|debug540"
    "system/air/encoder.hpp|binned544"
    "system/air/encoder.hpp|debug540"
    "system/air/unit.hpp|binned544"
    "system/air/unit.hpp|debug540"
    "tools/test/hud_shot.cpp|binned544"
    "tools/test/hud_shot.cpp|debug540"
    "tools/test/model_test.cpp|binned544"
    "tools/test/model_test.cpp|debug540")
# C. Record-tuple derivations (audit delete-now item 6, owned
#    outside W1): fast/strip profile names in the settings
#    record log line and their tuple tables. Deleting them
#    changes the record string, which must be announced.
#    Expiry: that deletion; then this group goes whole.
set(allowlist_c

set(allowlist ${allowlist_a} ${allowlist_b} ${allowlist_c})

if(PRUNED_SELFTEST)
    set(tmp "/tmp/pruned_selftest")
    if(DEFINED ENV{TMPDIR} AND NOT "$ENV{TMPDIR}" STREQUAL "")
        set(tmp "$ENV{TMPDIR}/pruned_selftest")
    endif()
    file(REMOVE_RECURSE "${tmp}")
    set(failures 0)
    set(cases 0)
    # run_case(<name> <dir> <expect: pass|fail> <must-contain>)
    macro(run_case name dir expect must)
        math(EXPR cases "${cases} + 1")
        execute_process(
            COMMAND ${CMAKE_COMMAND} -DSRC=${dir}
                    -P ${CMAKE_CURRENT_LIST_FILE}
            RESULT_VARIABLE _rc OUTPUT_VARIABLE _out
            ERROR_VARIABLE _err)
        set(_all "${_out}${_err}")
        if(expect STREQUAL "fail" AND _rc EQUAL 0)
            message(SEND_ERROR "selftest ${name}: gate PASSED on planted tree ${dir}")
            math(EXPR failures "${failures} + 1")
        elseif(expect STREQUAL "pass" AND NOT _rc EQUAL 0)
            message(SEND_ERROR "selftest ${name}: gate FAILED on clean tree ${dir}: ${_all}")
            math(EXPR failures "${failures} + 1")
        elseif(NOT "${must}" STREQUAL "" AND NOT _all MATCHES "${must}")
            message(SEND_ERROR "selftest ${name}: output lacks '${must}': ${_all}")
            math(EXPR failures "${failures} + 1")
        endif()
    endmacro()
    foreach(id IN LISTS forbidden_ids)
        set(dir "${tmp}/planted_${id}")
        file(MAKE_DIRECTORY "${dir}/sub")
        file(WRITE "${dir}/sub/planted.cpp" "${forbidden_${id}_sample}\n")
        run_case("planted_${id}" "${dir}" fail "${id}")
    endforeach()
    # Other text extensions are scanned too, comments included.
    file(MAKE_DIRECTORY "${tmp}/ext_md" "${tmp}/ext_py" "${tmp}/ext_cmake")
    file(WRITE "${tmp}/ext_md/notes.md" "Camera Lock must be OFF\n")
    file(WRITE "${tmp}/ext_py/tool.py" "phase_auto = 1\n")
    file(WRITE "${tmp}/ext_cmake/extra.cmake" "# BUFFER mode\n")
    run_case("ext_md" "${tmp}/ext_md" fail "camera_lock")
    run_case("ext_py" "${tmp}/ext_py" fail "phase_auto")
    run_case("ext_cmake" "${tmp}/ext_cmake" fail "buffer")
    # Clean tree passes; third_party is excluded.
    file(MAKE_DIRECTORY "${tmp}/clean/third_party")
    file(WRITE "${tmp}/clean/ok.cpp" "// beam target is constant 4 ms\nint phase_target_ms;\n")
    file(WRITE "${tmp}/clean/third_party/vendor.cpp" "// Camera Lock\n")
    run_case("clean" "${tmp}/clean" pass "")
    # Allowlist is exact file+term: the term in its allowlisted
    # file passes, the same term in any other file fails.
    file(MAKE_DIRECTORY "${tmp}/allow/app" "${tmp}/allow/other")
    file(WRITE "${tmp}/allow/app/ascent_main.cpp" "// Camera Lock\n")
    run_case("allowlisted_file" "${tmp}/allow" pass "")
    file(WRITE "${tmp}/allow/other/elsewhere.cpp" "// Camera Lock\n")
    run_case("allowlist_exact" "${tmp}/allow" fail "camera_lock")
    # The checked-in fixture tree must fail.
    run_case("fixture" "${SRC}/tools/test/pruned_fixture" fail "pruned symbol")
    file(REMOVE_RECURSE "${tmp}")
    if(failures GREATER 0)
        message(FATAL_ERROR "pruned selftest: ${failures}/${cases} cases wrong")
    endif()
    message(STATUS "pruned selftest: ${cases} cases, gate red on every plant")
    return()
endif()

file(GLOB_RECURSE sources RELATIVE "${SRC}"
    "${SRC}/*.cpp" "${SRC}/*.hpp" "${SRC}/*.c" "${SRC}/*.h"
    "${SRC}/*.py" "${SRC}/*.md" "${SRC}/*.cmake" "${SRC}/*.txt"
    "${SRC}/*.in" "${SRC}/*.sh" "${SRC}/*.service" "${SRC}/*.yaml"
    "${SRC}/*.svg" "${SRC}/LICENSE")
list(SORT sources)

set(hits 0)
set(scanned 0)
foreach(f IN LISTS sources)
    if(f MATCHES "^third_party/" OR f MATCHES "^\\.git/" OR
       f MATCHES "^tools/test/pruned_fixture/" OR
       f STREQUAL "tools/check_pruned.cmake")
        continue()
    endif()
    math(EXPR scanned "${scanned} + 1")
    file(READ "${SRC}/${f}" content)
    foreach(id IN LISTS forbidden_ids)
        if("${f}|${id}" IN_LIST allowlist)
            continue()
        endif()
        set(_present FALSE)
        foreach(needle IN LISTS forbidden_${id}_needles)
            string(FIND "${content}" "${needle}" _pos)
            if(NOT _pos EQUAL -1)
                set(_present TRUE)
                break()
            endif()
        endforeach()
        if(NOT _present)
            continue()
        endif()
        file(STRINGS "${SRC}/${f}" lines)
        set(lineno 0)
        foreach(line IN LISTS lines)
            math(EXPR lineno "${lineno} + 1")
            if(line MATCHES "${forbidden_${id}_regex}")
                message(SEND_ERROR
                    "pruned symbol '${id}' in ${f}:${lineno}: ${line}")
                math(EXPR hits "${hits} + 1")
            endif()
        endforeach()
    endforeach()
endforeach()

if(hits GREATER 0)
    message(FATAL_ERROR
        "pruned symbols: ${hits} hit(s) in ${scanned} scanned files "
        "(allowlist is exact file+term; see tools/check_pruned.cmake)")
endif()
message(STATUS
    "pruned symbols: none in ${scanned} scanned files "
    "(tombstones/gated remnants allowlisted by exact file+term)")
