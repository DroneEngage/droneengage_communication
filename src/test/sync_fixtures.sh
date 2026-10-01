#!/bin/bash
# sync_fixtures.sh — copy the shared conformance vectors from the
# webclient repo into src/test/fixtures/.
#
# The vectors are authored next to the TS reference implementation
# (worldModel.ts); the C++ conformance test (test_wm_core) reads the
# synced copy so both languages are pinned by the identical fixture.
#
# Usage:  ./sync_fixtures.sh [path-to-webclient-repo]
# Default webclient repo: ../../droneengage_webclient_react

set -e

WEBCLIENT="${1:-../../droneengage_webclient_react}"
SRC="$WEBCLIENT/src/js/core/mission/__fixtures__"
DST="$(dirname "$0")/fixtures"

if [ ! -d "$SRC" ]; then
    echo "webclient fixtures not found at $SRC" >&2
    exit 1
fi

mkdir -p "$DST"
cp "$SRC"/wm_vectors.json "$DST"/wm_vectors.json
echo "synced wm_vectors.json -> $DST"
