#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" ]]; then
    echo "Aufruf: bash integration/pc-test/export_snapshot.sh [ZIEL.zip]"
    echo "Exportiert den festen getesteten Code-Commit, ohne Build-Dateien oder Python-Umgebung."
    exit 0
fi
entry_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "$entry_dir/../.." && pwd)"
read -r tested_commit < "$entry_dir/tested-commit.txt"
if [[ ! "$tested_commit" =~ ^[0-9a-f]{40}$ ]]; then
    echo "Ungültiger Commit in tested-commit.txt." >&2
    exit 1
fi
archive_file="${1:-$repo_root/data/exports/robotik-pc-test-2026-10-27.zip}"
git -C "$repo_root" cat-file -e "$tested_commit^{commit}"
mkdir -p -- "$(dirname -- "$archive_file")"
git -C "$repo_root" archive --format=zip --prefix=robotik-pc-test-2026-10-27/ \
    --output="$archive_file" "$tested_commit"
echo "Getesteter Code exportiert: $archive_file"
