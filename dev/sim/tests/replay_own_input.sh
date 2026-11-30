#!/bin/sh
# lbr_replay refuses to write its output over its input, whether named by the
# same path, another spelling of it, or a link, and leaves the log as it was.
#   replay_own_input.sh LBR_REPLAY RUN.lbrlog WORK_DIR
set -u
replay=$1 run=$2 work=$3

rm -rf "$work"
mkdir -p "$work" || exit 1
cp "$run" "$work/in.lbrlog" || exit 1
ln -s in.lbrlog "$work/sym.lbrlog" || exit 1
ln "$work/in.lbrlog" "$work/hard.lbrlog" || exit 1
before=$(cksum < "$work/in.lbrlog")

for out in "$work/in.lbrlog" "$work/./in.lbrlog" "$work/sym.lbrlog" "$work/hard.lbrlog"; do
    "$replay" "$work/in.lbrlog" "$out"
    rc=$?
    if [ "$rc" -ne 2 ]; then
        echo "lbr_replay wrote over its input as $out (exit $rc)"
        exit 1
    fi
done
if [ "$(cksum < "$work/in.lbrlog")" != "$before" ]; then
    echo "the input log changed"
    exit 1
fi
# Another file is fine.
"$replay" "$work/in.lbrlog" "$work/out.lbrlog" --check || exit 1
test -s "$work/out.lbrlog"
