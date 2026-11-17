#!/bin/bash
# sync_fixtures.sh — copy the shared conformance vectors from the
# webclient repo into src/test/fixtures/.
#
# The vectors are authored next to the TS reference implementation
# (worldModel.ts); the C++ conformance test (test_wm_core) reads the
# synced copy so both languages are pinned by the identical fixture.
#
# Usage:  ./sync_fixtures.sh [path-to-webclient-repo]
# Default webclient repo: the sibling checkout next to this repo
# (<workspace>/droneengage_webclient_react) - resolved from this script's
# own folder, so it works from any working directory.

set -e

HERE="$(cd "$(dirname "$0")" && pwd)"
WEBCLIENT="${1:-$HERE/../../../droneengage_webclient_react}"
SRC="$WEBCLIENT/src/js/core/mission/test/__fixtures__"
DST="$HERE/fixtures"

if [ ! -d "$SRC" ]; then
    echo "webclient fixtures not found at $SRC" >&2
    exit 1
fi

mkdir -p "$DST"
cp "$SRC"/wm_vectors.json "$DST"/wm_vectors.json
echo "synced wm_vectors.json -> $DST"
cp "$SRC"/fact_cover_vectors.json "$DST"/fact_cover_vectors.json
echo "synced fact_cover_vectors.json -> $DST"
cp "$SRC"/expr_vectors.json "$DST"/expr_vectors.json
echo "synced expr_vectors.json -> $DST"
cp "$SRC"/geo_vectors.json "$DST"/geo_vectors.json
echo "synced geo_vectors.json -> $DST"
# P4B-04: the instantiation pipeline vectors (de_inst <-> instantiate.ts)
cp "$SRC"/inst_vectors.json "$DST"/inst_vectors.json
echo "synced inst_vectors.json -> $DST"
# P4B-05: the allocation assignment vectors (alloc/ <-> alloc/assign.ts)
cp "$SRC"/alloc_vectors.json "$DST"/alloc_vectors.json
echo "synced alloc_vectors.json -> $DST"

cp "$SRC"/sep_vectors.json "$DST"/sep_vectors.json
echo "synced sep_vectors.json -> $DST"
# P4B-03A: the pattern goldens live in __golden__ next to the op sources;
# the concave-terrain package is the supervisor fixture for
# set.cam_trigg / lane-action / mid-lane-resume behaviour.
cp "$WEBCLIENT/src/js/core/mission/test/__golden__"/pattern_survey_concave_terrain.pkg.json "$DST"/pattern_survey_concave_terrain.pkg.json
echo "synced pattern_survey_concave_terrain.pkg.json -> $DST"
# P4F-05: the launch-envelope package golden (de_pkg <-> compile.ts);
# test_sv_package reads this fixture for the launch-auth checks.
cp "$WEBCLIENT/src/js/core/mission/test/__golden__"/launch_envelope.pkg.json "$DST"/launch_envelope.pkg.json
echo "synced launch_envelope.pkg.json -> $DST"
