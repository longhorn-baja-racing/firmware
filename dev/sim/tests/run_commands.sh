#!/bin/sh
# Feed a command file to lbr_sim --interactive and count the outcome:
#   run_commands.sh LBR_SIM OUT_DIR COMMANDS ERRORS CHECKS
# passes when exactly ERRORS commands were refused and CHECKS checks ran, all
# of them passing. For commands that must fail, which a scenario cannot hold
# (a failed command stops a scenario).
set -u
sim=$1 out_dir=$2 commands=$3 want_errors=$4 want_checks=$5

out=$("$sim" --interactive --out "$out_dir" < "$commands") || { echo "lbr_sim failed"; exit 1; }
printf '%s\n' "$out" | grep -E '"ev":"(error|check)"'

errors=$(printf '%s\n' "$out" | grep -c '"ev":"error"')
passed=$(printf '%s\n' "$out" | grep -c '"ev":"check","t":[0-9.]*,"ok":true')
failed=$(printf '%s\n' "$out" | grep -c '"ev":"check","t":[0-9.]*,"ok":false')
echo "$errors commands refused (want $want_errors), $passed checks passed (want $want_checks), $failed failed"
[ "$errors" -eq "$want_errors" ] && [ "$passed" -eq "$want_checks" ] && [ "$failed" -eq 0 ]
