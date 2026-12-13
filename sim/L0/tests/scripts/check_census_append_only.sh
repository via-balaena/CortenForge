#!/usr/bin/env bash
# The parity census compares against a snapshot of the repository's MJCF
# (assets/census/docs/) and MuJoCo's golden data for it (assets/census/golden/).
# Both only gain files: a doc's golden is never regenerated or edited to make it
# agree, and a doc is never edited or removed, so the census can only see more.
# bounds.json, fields.json and flex_bvh.json (MuJoCo's geom bounds, the fields
# the goldens hold since Rigid-loading RL-12e, and each flex's hierarchy nodes
# since RL-12e2, for the goldens written before they held them) are written
# once, like a golden. The manifest only gains lines, and
# names each doc and only docs. The four
# files the census rewrites by design — golden/meta.json, verdicts.tsv,
# divergences.tsv and manifest.tsv — are the exceptions to "no modified file".
#
# It also runs check_census_verdicts.py, which holds the rules for the hand
# edits verdicts.tsv may take.
#
# Usage: check_census_append_only.sh <base-ref>
#   Checks the range <base-ref>...HEAD, and each commit of it against its
#   parent, so a commit cannot edit a file an earlier commit of the same
#   branch added.
set -euo pipefail

[[ $# -eq 1 && -n $1 ]] || { echo "usage: check_census_append_only.sh <base-ref>" >&2; exit 2; }
base=$1
here="$(cd "$(dirname "$0")" && pwd)"
cd "$(git rev-parse --show-toplevel)"
dir=sim/L0/tests/assets/census
mutable="^$dir/(golden/meta\.json|verdicts\.tsv|divergences\.tsv|manifest\.tsv)\$"

status=0
# The doc ids under docs/ at <ref>, and the ids manifest.tsv names there.
doc_ids() {
    git ls-tree --name-only "$1" -- "$dir/docs/" | sed -n 's|^.*/\([^/]*\)\.xml$|\1|p' | sort -u
}
manifest_ids() {
    { git show "$1:$dir/manifest.tsv" 2>/dev/null || true; } | { grep -v '^#' || true; } \
        | cut -f1 | sed '/^$/d' | sort -u
}

# check <from> <to> <label>
check() {
    local changed removed_lines
    # --no-renames: a renamed file is a deletion plus an addition, and must fail.
    # --diff-filter=a: every change but an addition (modified, deleted, type changed).
    changed="$(git diff --no-renames --name-only --diff-filter=a "$1" "$2" -- "$dir" \
        | grep -Ev "$mutable" || true)"
    removed_lines="$(git diff --no-renames --numstat "$1" "$2" -- "$dir/manifest.tsv" \
        | awk '{ n += $2 } END { print n + 0 }')"
    if [[ -n "$changed" ]]; then
        echo "::error::$3: the census snapshot and golden are append-only; modified or deleted:"
        echo "$changed"
        status=1
    fi
    if [[ "$removed_lines" -gt 0 ]]; then
        echo "::error::$3: $dir/manifest.tsv only gains lines; $removed_lines removed"
        status=1
    fi
    unlisted="$(comm -23 <(doc_ids "$2") <(manifest_ids "$2"))"
    unbacked="$(comm -13 <(doc_ids "$2") <(manifest_ids "$2"))"
    if [[ -n "$unlisted" ]]; then
        echo "::error::$3: docs with no manifest.tsv line:"
        echo "$unlisted"
        status=1
    fi
    if [[ -n "$unbacked" ]]; then
        echo "::error::$3: manifest.tsv names no doc for:"
        echo "$unbacked"
        status=1
    fi
    python3 -I "$here/check_census_verdicts.py" "$1" "$2" "$3" || status=1
}

merge_base="$(git merge-base "$base" HEAD)"
check "$merge_base" HEAD "$base...HEAD"
# A merge is checked against each of its parents: against the one that holds
# a file, an edit to it is a modification.
for commit in $(git rev-list --reverse "$merge_base"..HEAD); do
    for parent in $(git log --format=%P -n 1 "$commit"); do
        check "$parent" "$commit" "commit $(git rev-parse --short "$commit")"
    done
done
[[ $status -eq 0 ]] && echo "census snapshot: append-only against $base, and in each commit since"
exit $status
