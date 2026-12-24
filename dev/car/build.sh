#!/bin/sh -e
# Builds the car with Tesla's library, at the commit that the port is based on. Needs Go.
here=$(cd "$(dirname "$0")" && pwd)
src=$(mktemp -d)
trap 'chmod -R u+w "$src"; rm -rf "$src"' EXIT
commit=$(sed -n 's/^teslamotors\/vehicle-command \([0-9a-f]*\).*/\1/p' "$here/../../lib/vehicle-command/UPSTREAM")
git clone -q "${UPSTREAM:-https://github.com/teslamotors/vehicle-command}" "$src/lib"
cd "$src/lib"
git checkout -q "$commit"
mkdir cmd/dev-car
cp "$here/main.go" cmd/dev-car/
mkdir -p "$here/../data"
go build -o "$here/../data/car" ./cmd/dev-car
