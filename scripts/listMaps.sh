#!/usr/bin/env bash

# Lists the saved maps, the names load-map.sh takes.
shopt -s nullglob
for MAP in "${HOME}/.arlobot/rosmaps/"*.posegraph; do
  basename "${MAP}" .posegraph
done
