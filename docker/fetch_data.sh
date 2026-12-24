#!/usr/bin/env bash
# Fetch the small_town_simulation sequence of the DOALS dataset (ETH Research Collection,
# doi:10.3929/ethz-c-000788171, CC BY 4.0; 1.72 GB zip, 8.7 GB unpacked). Resumable.
# usage: bash docker/fetch_data.sh <data_dir>
set -euo pipefail
DATA="${1:?usage: fetch_data.sh <data_dir>}"
URL="https://www.research-collection.ethz.ch/server/api/core/bitstreams/fc1fce40-eaa6-4d44-8c20-a7756cbc13f5/content"
MD5="2d08b099057584d721c5c100c7e52b8d"
ZIP="$DATA/small_town_simulation.zip"
mkdir -p "$DATA"
if ! echo "$MD5  $ZIP" | md5sum --check --status 2>/dev/null; then
  curl -fL --retry 10 --retry-delay 10 -C - -o "$ZIP" "$URL"
  echo "$MD5  $ZIP" | md5sum --check
fi
unzip -n -j "$ZIP" -d "$DATA/small_town_simulation"
