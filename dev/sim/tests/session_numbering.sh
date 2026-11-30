#!/bin/sh
# Two runs into one out dir: the second continues the session numbering and
# leaves the first run's log as it was.
#   session_numbering.sh LBR_SIM OUT_DIR
set -eu
sim=$1 dir=$2

rm -rf "$dir"
"$sim" --out "$dir" --duration 1 > /dev/null
test -s "$dir/00000001.lbrlog"
before=$(cksum < "$dir/00000001.lbrlog")
"$sim" --out "$dir" --duration 1 > /dev/null
test -s "$dir/00000002.lbrlog"
after=$(cksum < "$dir/00000001.lbrlog")
if [ "$before" != "$after" ]; then
    echo "the first run's session log was overwritten"
    exit 1
fi
# A gap below the highest number is not reused: the next run goes after it.
rm "$dir/00000001.lbrlog"
"$sim" --out "$dir" --duration 1 > /dev/null
test -s "$dir/00000003.lbrlog"
test ! -e "$dir/00000001.lbrlog"
echo "session logs numbered 1, 2, 3 across three runs"
