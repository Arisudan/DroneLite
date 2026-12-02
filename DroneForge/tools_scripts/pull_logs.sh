#!/usr/bin/env bash
# Pull the other laptop's logs from GitHub into this laptop's DroneForge/docs so they can be read / analysed here (2026-12-02).
#   tools_scripts/pull_logs.sh        (DF_REPO = the git clone to pull in, default ~/DroneLite_push; DF_PULL=0 skips the `git pull`)
# Copies only files that are not here yet (never overwrites): hold csv -> docs/status_logs/hold_live, recorder files -> docs/flights, <host>__NAME.BFL.gz -> docs/fc_logs/<date>/<host>__NAME.BFL
# (unpacked). Logs tagged with THIS laptop's name are skipped. Prints what is new.
set -euo pipefail
DF="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; HOST="$(hostname -s)"; REPO="${DF_REPO:-$HOME/DroneLite_push}"
[ -d "$REPO/.git" ] || { echo "no clone at $REPO (set DF_REPO)"; exit 1; }
[ "${DF_PULL:-1}" = 0 ] || git -C "$REPO" pull -q --ff-only origin main
SRC="$REPO/DroneForge/docs"; NEW=(); 
copy_new() {  # $1 = sub folder
  [ -d "$SRC/$1" ] || return 0; mkdir -p "$DF/docs/$1"
  while IFS= read -r -d '' f; do d="$DF/docs/$1/$(basename "$f")"; [ -e "$d" ] || { cp -p "$f" "$d"; NEW+=("$1/$(basename "$f")"); }; done < <(find "$SRC/$1" -maxdepth 1 -type f -print0)
}
copy_new status_logs/hold_live; copy_new flights
if [ -d "$SRC/fc_logs" ]; then
  while IFS= read -r -d '' gz; do
    base="$(basename "$gz" .gz)"; tag="${base%%__*}"; [ "$tag" != "$HOST" ] || continue
    day="$(basename "$(dirname "$gz")")"; d="$DF/docs/fc_logs/$day/$base"; mkdir -p "$(dirname "$d")"
    [ -e "$d" ] || { gunzip -c "$gz" > "$d"; NEW+=("fc_logs/$day/$base"); }
  done < <(find "$SRC/fc_logs" -mindepth 2 -maxdepth 2 -type f -name '*.BFL.gz' -print0)
fi
if [ ${#NEW[@]} -eq 0 ]; then echo "no new logs"; else echo "== ${#NEW[@]} new file(s) in $DF/docs:"; printf '   %s\n' "${NEW[@]}" | sort | tail -40; fi
