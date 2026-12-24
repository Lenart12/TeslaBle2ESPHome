#!/bin/sh -e
# Regenerates testdata/commands.txt with Tesla's library, and builds the simulated car for the tests:
#   ./generate.sh <a clone of teslamotors/vehicle-command> <where to put the car>
# Then: CAR=<that path> build/vehicle_command_test
here=$(cd "$(dirname "$0")" && pwd)
car=$(realpath "$2")
cd "$1"
trap 'rm -rf pkg/vehicle/golden_test.go cmd/simulated-car' EXIT
cp "$here/golden_test.go" pkg/vehicle/golden_test.go
mkdir -p cmd/simulated-car
cp "$here/car.go" cmd/simulated-car/main.go
GOLDEN="$here/../testdata/commands.txt" go test ./pkg/vehicle -run '^TestGolden$' -count=1
go build -o "$car" ./cmd/simulated-car
