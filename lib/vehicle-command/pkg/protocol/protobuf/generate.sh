#!/bin/bash
# Regenerates the nanopb code from Tesla's unmodified .proto files.
# Usage: generate.sh /path/to/nanopb-0.4.9.3   (needs python3 with protobuf, and protoc)
set -e
cd "$(dirname "$0")"
gen="python3 $1/generator/nanopb_generator.py -q -I . -I /usr/include --cpp-descriptors"
$gen ./*.proto
$gen -D . google/protobuf/timestamp.proto
