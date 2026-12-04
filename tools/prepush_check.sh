#!/usr/bin/env bash
# Usage: prepush_check.sh <ref> [--exclude PKG]...
# Checks the whole history reachable from <ref> before pushing.
# Exit: 0 pass, 1 problems found, 2 usage error or missing .local/denylist.txt.
set -u

if [ $# -lt 1 ]; then
  echo "usage: $0 <ref> [--exclude PKG]..." >&2
  exit 2
fi
ref=$1
shift
excludes=()
while [ $# -gt 0 ]; do
  case $1 in
    --exclude)
      [ $# -ge 2 ] || { echo "--exclude needs a package name" >&2; exit 2; }
      excludes+=("$2")
      shift 2
      ;;
    *)
      echo "unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

root=$(git rev-parse --show-toplevel 2>/dev/null) || { echo "not in a git repo" >&2; exit 2; }
cd "$root" || exit 2
denylist=.local/denylist.txt
[ -f "$denylist" ] || { echo "missing $denylist" >&2; exit 2; }
git rev-parse --verify -q "$ref^{commit}" >/dev/null || { echo "bad ref: $ref" >&2; exit 2; }

fail=0

# 1. excluded packages must not appear anywhere in history
for pkg in ${excludes[@]+"${excludes[@]}"}; do
  hits=$(git log "$ref" --oneline -- "$pkg/")
  if [ -n "$hits" ]; then
    echo "FAIL: excluded package $pkg/ appears in history:"
    echo "$hits"
    fail=1
  fi
done

# 2. denylisted words and generic patterns in full history (messages and text diffs), one pass.
#    The denylist is normalised first: CR stripped, a missing final newline
#    tolerated, blank lines dropped (a blank pattern would match everything).
#    Generic patterns: local absolute paths and private IPv4 ranges. Binary
#    files are skipped by git log -p itself (no --text), so meshes cannot
#    cause false positives. Removed lines count too: a path that was added
#    and later deleted is still in history.
#    Only the commit and the matching word or pattern name are printed, never the line.
words=$(mktemp) || exit 2
trap 'rm -f "$words"' EXIT
tr -d '\r' < "$denylist" | awk 'NF { sub(/^[ \t]+/, ""); sub(/[ \t]+$/, ""); if (length($0)) print tolower($0) }' > "$words"
# The generic patterns are built from pieces so that this script does not match itself.
hits=$(git log -p --format='@@COMMIT@@ %H%n%B' "$ref" | awk -v wf="$words" '
  BEGIN {
    while ((getline w < wf) > 0) list[++n] = w
    pre = "(^|[^0-9.])"
    ip = pre "(" "10" "|172[.](1[6-9]|2[0-9]|3[01])|192[.]" "168" ")[.][0-9]+[.][0-9]+([^0-9]|$)"
    np = 3
    pat[1] = "/" "home/";  nm[1] = "local path /" "home/"
    pat[2] = "/" "mnt/";   nm[2] = "local path /" "mnt/"
    pat[3] = "/" "Users/"; nm[3] = "local path /" "Users/"
  }
  /^@@COMMIT@@ / { c = substr($2, 1, 12); next }
  {
    l = tolower($0)
    for (i = 1; i <= n; i++)
      if (index(l, list[i]) && !((c SUBSEP i) in seen)) {
        seen[c, i] = 1
        print "FAIL: denylisted word \x27" list[i] "\x27 in commit " c
      }
    for (j = 1; j <= np; j++)
      if (index($0, pat[j]) && !((c SUBSEP "p" j) in seen)) {
        seen[c, "p" j] = 1
        print "FAIL: " nm[j] " in commit " c
      }
    if ($0 ~ ip && !((c SUBSEP "ip") in seen)) {
      seen[c, "ip"] = 1
      print "FAIL: private IPv4 address in commit " c
    }
  }')
if [ -n "$hits" ]; then
  echo "$hits"
  fail=1
fi

# 3. every author/committer address must be a GitHub noreply address
bad=$(git log "$ref" --format='%ae%n%ce' | sort -u | grep -v '@users\.noreply\.github\.com$')
if [ -n "$bad" ]; then
  echo "FAIL: non-noreply addresses in history:"
  echo "$bad"
  fail=1
fi

if [ $fail -eq 0 ]; then echo "prepush check: OK"; fi
exit $fail
