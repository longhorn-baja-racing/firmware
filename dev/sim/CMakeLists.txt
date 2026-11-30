# Car simulator: the real firmware logic (lbr_core, the node plans) on a
# simulated car. Scenarios in scenarios/ run as CTest tests.
add_executable(lbr_sim main.c sim_core.c sim_platform.c sim_boot.c sim_report.c sim_cmd.c vbus.c world.c)
target_link_libraries(lbr_sim PRIVATE lbr_plans lbr_car_logic lbr_core m)
lbr_apply_warnings(lbr_sim)

file(GLOB LBR_SIM_SCENARIOS CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/scenarios/*.sim")
foreach(scenario IN LISTS LBR_SIM_SCENARIOS)
    get_filename_component(name "${scenario}" NAME_WE)
    # The simulator never overwrites a session log (a second run into the same
    # dir continues the numbering), so each scenario starts from an empty dir and
    # its first Central log is 00000001.lbrlog.
    add_test(NAME sim_${name}_clean
             COMMAND ${CMAKE_COMMAND} -E remove_directory "${CMAKE_CURRENT_BINARY_DIR}/runs/${name}")
    add_test(NAME sim_${name}
             COMMAND lbr_sim --out "${CMAKE_CURRENT_BINARY_DIR}/runs/${name}" "${scenario}")
    set_tests_properties(sim_${name}_clean PROPERTIES FIXTURES_SETUP simclean_${name})
    set_tests_properties(sim_${name} PROPERTIES FIXTURES_SETUP simlog_${name}
                                                FIXTURES_REQUIRED simclean_${name})
endforeach()

# Replay (lbr_replay): the car logic re-run on each scenario's Central log reproduces
# every recorded output bit for bit. (In sd_card only the first file starts at boot;
# the ones opened after the card comes back start mid-session.)
foreach(name IN ITEMS nominal car_logic can_faults node_missing wheel_hubs sensor_faults time_sync
                      wifi sd_card logic_plausibility fuel_keep)
    add_test(NAME replay_${name}
             COMMAND lbr_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/${name}/00000001.lbrlog" --check)
    set_tests_properties(replay_${name} PROPERTIES FIXTURES_REQUIRED simlog_${name})
endforeach()
# After the Central reboots (time_sync), the new session replays too: tasks start
# cold on every start (their init resets their state).
add_test(NAME replay_after_reboot
         COMMAND lbr_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/time_sync/00000002.lbrlog" --check)
set_tests_properties(replay_after_reboot PROPERTIES FIXTURES_REQUIRED simlog_time_sync)
# State a task kept across a restart (fuel used) is restored from the log's KEEP
# record, and a LOGIC RESET command is replayed where it happened.
add_test(NAME replay_after_restore
         COMMAND lbr_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/fuel_keep/00000002.lbrlog" --check)
set_tests_properties(replay_after_restore PROPERTIES FIXTURES_REQUIRED simlog_fuel_keep)
add_test(NAME replay_logic_reset
         COMMAND lbr_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/fuel_keep/00000003.lbrlog" --check)
set_tests_properties(replay_logic_reset PROPERTIES FIXTURES_REQUIRED simlog_fuel_keep)
# ... and a change to the logic shows: without the brakes task the replay must differ.
add_test(NAME replay_detects_change
         COMMAND lbr_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/00000001.lbrlog" --check
                 --drop-task brakes)
set_tests_properties(replay_detects_change PROPERTIES FIXTURES_REQUIRED simlog_car_logic WILL_FAIL TRUE)
# ... a log cut off mid-tick (power loss) still checks: the outputs the cut took
# are not differences ...
add_test(NAME replay_cut_mid_tick
         COMMAND sh -c "$<TARGET_FILE:cut_mid_tick> \"$1\" \"$2\" && $<TARGET_FILE:lbr_replay> \"$2\" --check"
                 cut_mid_tick "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/00000001.lbrlog"
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/cut.lbrlog")
set_tests_properties(replay_cut_mid_tick PROPERTIES FIXTURES_REQUIRED simlog_car_logic)
# ... and a replay's own output replays again (its Replay/ records are left out).
add_test(NAME replay_of_replay
         COMMAND sh -c "$<TARGET_FILE:lbr_replay> \"$1\" \"$2\" && $<TARGET_FILE:lbr_replay> \"$2\" --check"
                 replay_of_replay "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/00000001.lbrlog"
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/replayed.lbrlog")
set_tests_properties(replay_of_replay PROPERTIES FIXTURES_REQUIRED simlog_car_logic)
# ... and it never writes its output over its input (same path, a link to it).
add_test(NAME replay_own_input
         COMMAND sh "${CMAKE_CURRENT_LIST_DIR}/tests/replay_own_input.sh" $<TARGET_FILE:lbr_replay>
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/car_logic/00000001.lbrlog"
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/replay_own_input")
set_tests_properties(replay_own_input PROPERTIES FIXTURES_REQUIRED simlog_car_logic)

# `set` refuses values an input cannot read (a negative, NaN, or infinite rate on
# a pulse pickup; a non-number) and lets a digital part return garbage (NaN,
# infinity, beyond float range), which the firmware must mark unavailable.
add_test(NAME sim_set_values
         COMMAND sh "${CMAKE_CURRENT_LIST_DIR}/tests/run_commands.sh" $<TARGET_FILE:lbr_sim>
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/set_values"
                 "${CMAKE_CURRENT_LIST_DIR}/tests/set_values.txt" 6 9)

# A second run into an out dir that holds a session log continues the numbering
# instead of overwriting it.
add_test(NAME sim_session_numbering
         COMMAND sh "${CMAKE_CURRENT_LIST_DIR}/tests/session_numbering.sh" $<TARGET_FILE:lbr_sim>
                 "${CMAKE_CURRENT_BINARY_DIR}/runs/session_numbering")
