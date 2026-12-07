#!/usr/bin/env bash
# Safety net for "simulations running all night, every night" (Tom
# 2026-10-21; cron 21:30, ON MIRA, as claw). The morning planner
# (plan_morning.sh) queues the night; if it failed, or queued too little,
# this tops the queue up to MIN_JOBS from night/fallback.job -- the job the
# planner judged most worth repeating -- with fresh seeds and unique --out
# names, so the GPU is never idle for want of a plan. Never touches a queue
# that is already full. Installed copy: ~/code/robot-mjx/night/.
# Each fallback teacher (a --robot legs job) is followed by its stock distil
# (infra/night_distill.sh -> <teacher>_s128r24): the legs track is graded on
# students, and on 2026-12-06 five fallback teachers ran with none. With an
# EMPTY queue (the planner did not run) it fills a whole night
# (FULL_NIGHT_JOBS = twelve teacher + distil pairs, Tom 2026-11-16); with a
# short planner queue it only tops up to MIN_JOBS, so leftovers never run
# ahead of the next plan for long.
set -uo pipefail
N=${NIGHT_DIR:-$HOME/code/robot-mjx/night}   # NIGHT_DIR / NO_NOTIFY: for testing
Q=$N/queue
FB=$N/fallback.job
MIN_JOBS=5
FULL_NIGHT_JOBS=${FULL_NIGHT_JOBS:-24}
NOTIFY_CMD=${NOTIFY_CMD:-$HOME/code/claude-runs/bin/notify-tom}   # Tom via the Claude app (Mattermost fallback); no Hermes (Tom 2026-11-19)
# Tom 2026-11-02: DM notifications OFF while Claude Code manages the sims;
# re-enable with NIGHT_DM_NOTIFY=1 (NO_NOTIFY still wins)
NOTIFY=$( [[ ${NIGHT_DM_NOTIFY:-} == 1 && -z ${NO_NOTIFY:-} ]] && echo 1 || echo 0 )
exec >> "$N/planner.log" 2>&1
have=$(ls "$Q" | grep -cE '^[0-9]' || true)
(( have >= MIN_JOBS )) && exit 0
echo "=== $(date) ensure_queue: $have job(s) queued, want at least $MIN_JOBS ==="
if [[ ! -s $FB ]] && [[ -x $N/claude_fix.sh ]]; then
  # fix-and-continue (Tom 2026-11-05)
  "$N/claude_fix.sh" ensure-queue-fallback "$N/planner.log" 30 <<EOF || true
ensure_queue.sh (21:30) found $have job(s) in $Q and no $FB to top the night
up to $MIN_JOBS from. Write $FB (same format as a queue job: optional BRANCH=,
# comments, one args line) with the stride job most worth repeating (STRIDE
FIRST), or queue tonight's jobs directly. ensure_queue re-checks after you exit.
EOF
  have=$(ls "$Q" | grep -cE '^[0-9]' || true)
  (( have >= MIN_JOBS )) && exit 0
fi
if [[ ! -s $FB ]]; then
  echo "!!! no $FB to top up from"
  if (( NOTIFY )); then
    "$NOTIFY_CMD" \
      "Get-up loop: only $have job(s) queued for tonight and no fallback.job -- the GPU will idle after them." || true
  fi
  exit 1
fi
BR=$(sed -n 's/^BRANCH=//p' "$FB" | head -1)
ARGS=$(grep -vE '^(BRANCH=|[[:space:]]*#|[[:space:]]*$)' "$FB" | tr '\n' ' ')
OUT=$(grep -oE -- '--out[= ][^ ]+' <<<"$ARGS" | awk -F'[= ]' '{print $2}')
[[ -n $OUT ]] || { echo "!!! $FB has no --out"; exit 1; }
ARGS=$(sed -E 's/ --seed[= ][0-9]+//' <<<"$ARGS")
want=$MIN_JOBS
(( have == 0 )) && want=$FULL_NIGHT_JOBS
echo "topping up to $want job(s)"
DISTIL=0
[[ $ARGS == *--robot* && -z $(sed -n 's/^CMD=//p' "$FB") ]] && DISTIL=1
added=()
k=0
while (( have < want )); do
  k=$((k + 1))
  NEW="${OUT}_fb$(date +%m%d)s$k"
  # unique: never reuse a name a run or a queued job already has
  if ls "$Q" "$Q/done" 2>/dev/null | grep -q -- "-$NEW\$" \
     || [[ -e $HOME/code/robot/sim/runs/$NEW || -e $HOME/code/robot-mjx/sim/runs/$NEW ]]; then
    continue
  fi
  JA=$(sed -E "s/--out[= ][^ ]+/--out $NEW/" <<<"$ARGS")
  STAMP="$(date +%m%d)2359$(printf %02d "$k")"
  printf 'BRANCH=%s\n# ensure_queue.sh %s: fallback.job (%s) with seed %d -- the planner queued only %d\n%s --seed %d\n' \
    "${BR:-main}" "$(date +%F)" "$OUT" "$((100 + k))" "$have" "$JA" "$((100 + k))" \
    > "$Q/${STAMP}0-$NEW"
  added+=("$NEW")
  have=$((have + 1))
  if (( DISTIL )); then
    printf 'BRANCH=%s\n# ensure_queue.sh %s: stock distil of the fallback teacher %s\nCMD=infra/night_distill.sh %s %s\nOUT=%s\n' \
      "${BR:-main}" "$(date +%F)" "$NEW" "$NEW" "${NEW}_s128r24" "${NEW}_s128r24" \
      > "$Q/${STAMP}1-distill_${NEW}_s128r24"
    added+=("${NEW}_s128r24")
    have=$((have + 1))
  fi
done
echo "queued ${added[*]}"
if (( NOTIFY )); then
  "$NOTIFY_CMD" \
    "Get-up loop: the planner left the night short; ensure_queue.sh added ${#added[@]} fallback job(s): ${added[*]}" || true
fi
