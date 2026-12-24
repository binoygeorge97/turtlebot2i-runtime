#!/bin/bash
# Build and run astra_capture against the vendor SDK. Everything stays in ~/orbbec-openni.
R=~/orbbec-openni/x64/OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux
W=~/orbbec-openni/capture
mkdir -p $W && cp ~/tools/astra_capture.cpp $W/ && cd $W || exit 1
g++ -std=c++17 -O2 -Wall -Wno-deprecated-declarations -I$R/sdk/Include astra_capture.cpp -o astra_capture \
    -L$R/sdk/libs -lOpenNI2 -Wl,-rpath,$R/sdk/libs 2>&1 | grep -E "error|warning: unused" | head -20
[ -x astra_capture ] || { echo "build failed"; exit 1; }
timeout 90 ./astra_capture "${1:-300}" $W 2>&1 | tail -40
echo "exit=$?"
ls -l $W/*.pgm $W/*.ppm 2>/dev/null
