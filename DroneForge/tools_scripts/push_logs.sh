#!/usr/bin/env bash
# Push this laptop's flight logs to GitHub so the other laptop (and Claude) can read them after `pull_logs.sh` (2026-12-02).
#   tools_scripts/push_logs.sh [--since YYYYMMDD] [--dry-run] [--no-push]
# What goes: docs/status_logs/hold_live/*.csv (GCS hold logs), docs/flights/* (recorder csv + events + summary), docs/fc_logs/<date>/*.BFL as <host>__NAME.BFL.gz (compressed, tagged with this
# laptop's name so two laptops never collide on LOG00001_053000.BFL). Raw .BFL are git-ignored. Only files newer than --since (default 20261130 / $DF_SINCE) are considered.
# Run it on the laptop whose DroneForge folder IS the git clone (the RTX laptop: ~/DroneLite/DroneForge). On another laptop set DF_REPO=<clone> and the logs are copied into it first.
# Safety: refuses files > 90 MB, never force-pushes, and aborts if any line of ~/.config/droneforge/no_push_patterns.txt (one secret string per line: the ELRS binding phrase / UID) occurs in a file.
# THE REPOSITORY IS PUBLIC: everything pushed here is public (usernames / paths in the event texts included). Use a private repo for logs if that matters (set DF_REPO to a clone of it).
set -euo pipefail
DF="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; HOST="$(hostname -s)"; SINCE="${DF_SINCE:-20261130}"; DRY=0; PUSH=1
while [ $# -gt 0 ]; do case "$1" in --since) SINCE="$2"; shift;; --dry-run) DRY=1;; --no-push) PUSH=0;; *) echo "unknown option $1"; exit 2;; esac; shift; done
REPO="${DF_REPO:-$(git -C "$DF" rev-parse --show-toplevel 2>/dev/null || true)}"
[ -n "$REPO" ] && [ -d "$REPO/.git" ] || { echo "no git clone found: run this inside the clone (~/DroneLite/DroneForge) or set DF_REPO=/path/to/clone"; exit 1; }
SRC="$DF/docs"; DEST="$REPO/DroneForge/docs"; SINCE_ISO="${SINCE:0:4}-${SINCE:4:2}-${SINCE:6:2}"
PATFILE="$HOME/.config/droneforge/no_push_patterns.txt"; ADDED=()
mkdir -p "$DEST/flights" "$DEST/status_logs/hold_live" "$DEST/fc_logs"
copy_plain() {   # $1 = sub folder, $2 = find name pattern
  [ -d "$SRC/$1" ] || return 0
  while IFS= read -r -d '' f; do
    rel="${f#$SRC/}"; [ "$SRC" = "$DEST" ] || { mkdir -p "$(dirname "$DEST/$rel")"; cp -p -n "$f" "$DEST/$rel"; }
    ADDED+=("DroneForge/docs/$rel")
  done < <(find "$SRC/$1" -maxdepth 1 -type f -name "$2" -newermt "$SINCE_ISO" -print0)
}
copy_plain status_logs/hold_live '*_hold.csv'
copy_plain flights '*.csv'; copy_plain flights '*.events.txt'; copy_plain flights '*.summary.txt'
if [ -d "$SRC/fc_logs" ]; then
  while IFS= read -r -d '' f; do
    name="$(basename "$f")"; case "$name" in *__*) continue;; esac                       # a log pulled from the other laptop: not ours to push
    day="$(basename "$(dirname "$f")")"; out="$DEST/fc_logs/$day/${HOST}__${name}.gz"; mkdir -p "$(dirname "$out")"
    [ -f "$out" ] || gzip -c "$f" > "$out"
    ADDED+=("DroneForge/docs/fc_logs/$day/${HOST}__${name}.gz")
  done < <(find "$SRC/fc_logs" -mindepth 2 -maxdepth 2 -type f -name '*.BFL' -newermt "$SINCE_ISO" -print0)
fi
[ ${#ADDED[@]} -gt 0 ] || { echo "no log files newer than $SINCE_ISO"; exit 0; }
for p in "${ADDED[@]}"; do   # size guard + secret scan on what would be committed
  f="$REPO/$p"; [ -f "$f" ] || continue
  [ "$(stat -c %s "$f")" -le 94371840 ] || { echo "STOP: $p is over 90 MB"; exit 1; }
  if [ -s "$PATFILE" ]; then
    case "$f" in *.gz) hit=$(zcat "$f" | grep -aFc -f "$PATFILE" || true);; *) hit=$(grep -aFc -f "$PATFILE" "$f" || true);; esac
    [ "${hit:-0}" = 0 ] || { echo "STOP: $p contains a string from $PATFILE (binding phrase / UID?). Nothing committed."; exit 1; }
  fi
done
cd "$REPO"; git add -- "${ADDED[@]}"
if git diff --cached --quiet; then echo "nothing new to commit (already in git)"; exit 0; fi
N=$(git diff --cached --name-only | wc -l); echo "== $N log file(s) to commit:"; git diff --cached --stat | tail -8
[ $DRY = 1 ] && { echo "DRY RUN: nothing committed (staged files are left staged: git reset to undo)"; git reset -q; exit 0; }
git commit -q -m "logs: $HOST $(date +%F_%H%M) ($N files)"
[ $PUSH = 1 ] || { echo "committed, NOT pushed (git push when ready)"; exit 0; }
git pull -q --rebase --autostash origin main; git push origin HEAD:main; echo "pushed: $(git log -1 --format='%h %s')"
