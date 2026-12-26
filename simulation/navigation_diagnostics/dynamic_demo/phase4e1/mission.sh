#!/usr/bin/env bash
set -eo pipefail
if [[ $# != 2 || ( $1 != --prepare-only && $1 != --execute-autonomous ) ]]; then
    printf 'Usage: %s --prepare-only|--execute-autonomous EVIDENCE_DIRECTORY\n' "$0" >&2
    exit 2
fi
exec "$(dirname "${BASH_SOURCE[0]}")/run.sh" "$2" "$1"
