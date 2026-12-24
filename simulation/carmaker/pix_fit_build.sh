#!/bin/bash
# Offline research. Pass a scratch directory with ext/ source trees and a CUDA SM.
set -eu
work=$(realpath "$1")
adapter=$(realpath "$(dirname "$0")/pix_fit.cu")
cd "$work"
export LIBRARY_PATH="${CUDA_HOME:-/usr/local/cuda}/lib:${LIBRARY_PATH:-}"
src=mip-splatting/submodules/diff-gaussian-rasterization
out="lib/${src%%/*}"
mkdir -p "$out"
flags=(-O3 -std=c++17 --use_fast_math -include cstdint -Xcompiler=-fPIC "-arch=sm_$2"
       -I"ext/$src/third_party/glm" -I"ext/$src/cuda_rasterizer")
for unit in forward backward rasterizer_impl; do
  file=ext/$src/cuda_rasterizer/$unit.cu
  if [[ ! -e "$out/$unit.o" || "$file" -nt "$out/$unit.o" ]]; then
    nvcc "${flags[@]}" -c "$file" -o "$out/$unit.o"
  fi
done
nvcc "${flags[@]}" -shared "$adapter" "$out"/{forward,backward,rasterizer_impl}.o -o "lib/mip.so"
