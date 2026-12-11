#!/usr/bin/env bash
# Fetches dim-app, the page SDK for DimOS Desktop apps (github.com/jeff-hykin/dim-app), into frontend/vendor/dim-app.
# Run it once after installing or updating the app, with internet. The page then works offline (on the robot's Wi-Fi).
# dim-app is not in this repo: it is not licensed for redistribution.
#   tools/fetch_dim_app.sh [tag]        default v0.26.0, the version the page is written for
set -euo pipefail
VERSION="${1:-v0.26.0}"
HERE="$(cd "$(dirname "$0")" && pwd)"
DEST="${DIM_APP_DEST:-$HERE/../frontend/vendor/dim-app}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
curl -fsSL "https://codeload.github.com/jeff-hykin/dim-app/tar.gz/refs/tags/$VERSION" | tar -xz -C "$TMP"
SRC="$TMP/dim-app-${VERSION#v}/source"
[ -f "$SRC/dim_app.js" ] || { echo "no dim-app source in the $VERSION download" >&2; exit 1; }
rm -rf "$DEST"
mkdir -p "$DEST"
# the page needs the modules only: no fonts (the page uses system fonts) and no TypeScript declarations
(cd "$SRC" && find . -type f ! -path './fonts/*' ! -name '*.d.ts') | while read -r f; do
    mkdir -p "$DEST/$(dirname "$f")"
    cp "$SRC/$f" "$DEST/$f"
done
echo "dim-app $VERSION in $DEST ($(find "$DEST" -type f | wc -l | tr -d ' ') files)"
