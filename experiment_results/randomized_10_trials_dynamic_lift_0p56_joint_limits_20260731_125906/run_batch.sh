#!/usr/bin/env bash

set -u

batch_dir="$(cd "$(dirname "$0")" && pwd)"
progress_path="${batch_dir}/batch_progress.tsv"

printf 'trial\tseed\tsuccess\texit_code\n' >"$progress_path"

while IFS=$'\t' read -r trial seed; do
  if [[ "$trial" == "trial" ]]; then
    continue
  fi

  set +e
  "${batch_dir}/run_trial.sh" "$trial" "$seed"
  trial_rc=$?
  set -e

  if [[ "$trial_rc" -eq 0 ]]; then
    success=1
  else
    success=0
  fi
  printf '%s\t%s\t%s\t%s\n' \
    "$trial" "$seed" "$success" "$trial_rc" >>"$progress_path"
done <"${batch_dir}/seeds.tsv"

echo "BATCH_COMPLETE results=${progress_path}"
