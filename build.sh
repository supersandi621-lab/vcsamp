#!/bin/bash
# Butuh Android NDK (r23+). Contoh: export NDK=~/android-ndk-r26b
for ABI in armeabi-v7a arm64-v8a; do
  cmake -B out/$ABI -DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake \
        -DANDROID_ABI=$ABI -DANDROID_PLATFORM=android-26 -DCMAKE_BUILD_TYPE=Release .
  cmake --build out/$ABI
  mkdir -p release/$ABI && cp out/$ABI/libVcs.so release/$ABI/Vcs.so
done
