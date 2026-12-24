#!/bin/bash
# Build astra_ir against the vendor SDK, next to the watcher. See astra_ir.cpp.
R=~/orbbec-openni/x64/OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux
W=~/orbbec-openni/guard
mkdir -p $W && cp ~/tools/astra_ir.cpp $W/ && cd $W || exit 1
g++ -std=c++17 -O2 -Wall -Wextra -Wno-deprecated-declarations -I$R/sdk/Include astra_ir.cpp -o astra_ir \
    -L$R/sdk/libs -lOpenNI2 -Wl,-rpath,$R/sdk/libs 2>&1 | grep -E "error|warning" | grep -v "OpenNI\|Include/" | head -20
[ -x astra_ir ] && echo built
