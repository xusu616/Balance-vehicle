#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
test_dir=$(mktemp -d "${TMPDIR:-/tmp}/balance-remote-tests.XXXXXX")
trap 'rm -rf -- "$test_dir"' EXIT
cc -std=c11 -Wall -Wextra -Werror -I"$project_dir/tests/fakes" -I"$project_dir/App" \
  "$project_dir/App/remote_control.c" "$project_dir/tests/test_remote_control.c" \
  -o "$test_dir/remote"
"$test_dir/remote"
cc -std=c11 -Wall -Wextra -Werror -I"$project_dir/tests/fakes" -I"$project_dir/App" \
  "$project_dir/App/bluetooth.c" "$project_dir/tests/test_bluetooth.c" \
  -o "$test_dir/bluetooth"
"$test_dir/bluetooth"
cc -std=c11 -Wall -Wextra -Werror -I"$project_dir/tests/fakes" -I"$project_dir/App" \
  "$project_dir/App/balance.c" "$project_dir/tests/test_balance.c" -lm \
  -o "$test_dir/balance"
"$test_dir/balance"
