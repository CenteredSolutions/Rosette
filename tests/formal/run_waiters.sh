#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
#
# Checks one property of RosetteMatchWaiters with TLC.
#
# Usage: tests/formal/run_waiters.sh <turned_away> <property> [remotes] [events] [max_waiting]
#   turned_away  rescan | forget
#   property     TypeOK | FloorsHeld | CapsHeld (invariants) | NoneStranded (liveness)
set -euo pipefail

turned_away=$1 property=$2 remotes=${3:-3} events=${4:-8} waiting=${5:-1}
here=$(cd "$(dirname "$0")" && pwd)
jar_dir=${TLA_TOOLS_DIR:-$HOME/.local/share/tlaplus/v1.7.4}
jar_sha=936a262061c914694dfd669a543be24573c45d5aa0ff20a8b96b23d01e050e88
echo "$jar_sha  $jar_dir/tla2tools.jar" | sha256sum --check --quiet

case $property in
    NoneStranded) check="PROPERTY $property" spec=FairSpec ;;
    *) check="INVARIANT $property" spec=Spec ;;
esac

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cp "$here"/RosetteMatchWaiters.tla "$work"/
cat > "$work/Waiters.cfg" <<CFG
CONSTANTS
    Endpoints = {"a", "b"}
    Remotes = {$(seq -s, "$remotes")}
    Floor = 1
    Cap = 3
    Capacity = 4
    MaxWaiting = $waiting
    Events = $events
    TurnedAway = "$turned_away"
SPECIFICATION $spec
$check
CHECK_DEADLOCK FALSE
CFG

docker run --rm --user "$(id -u):$(id -g)" -v "$work":/model -v "$jar_dir":/tla -w /model eclipse-temurin:21-jre \
    java -XX:+UseParallelGC -Xmx3g -cp /tla/tla2tools.jar tlc2.TLC \
    -workers "${TLC_WORKERS:-1}" -lncheck final -config Waiters.cfg -cleanup RosetteMatchWaiters.tla
