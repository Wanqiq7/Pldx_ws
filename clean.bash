#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

clean_outputs() {
    local kind="$1" output_dir
    for output_dir in "$workspace_dir/$kind" "$workspace_dir/$kind"[-_0-9]*; do
        # Only directories and links are generated outputs; never match scripts.
        if [[ -d "$output_dir" || -L "$output_dir" ]]; then
            rm -rf -- "$output_dir"
        fi
    done
}

case "${1:-all}" in
  build) clean_outputs build ;;
  install) clean_outputs install ;;
  log) rm -rf -- "$workspace_dir/log" ;;
  all)
    read -r -p "Remove build/, install/, legacy output variants, and log/? [y/N] " answer
    [[ "$answer" =~ ^[Yy]$ ]] || exit 0
    clean_outputs build
    clean_outputs install
    rm -rf -- "$workspace_dir/log"
    ;;
  *) echo "Usage: $0 [build|install|log|all]" >&2; exit 2 ;;
esac
