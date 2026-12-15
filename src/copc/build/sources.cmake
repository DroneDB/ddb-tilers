# SPDX-License-Identifier: MPL-2.0
# COPC builder: plan, scatter (memory bins or a spill file), deterministic bottom-up LOD,
# node encoding, COPC writer, metadata sidecar. Paths relative to src/.
list(APPEND DDBT_SOURCES
  copc/build/bin_store.cpp
  copc/build/kernels.cpp
  copc/build/lod.cpp
  copc/build/node_encoder.cpp
  copc/build/las_bytes.cpp
  copc/build/copc_writer.cpp
  copc/build/laz_writer.cpp
  copc/build/clip_volumes.cpp
  copc/build/copc_clip.cpp
  copc/build/point_transform.cpp
  copc/build/sidecar.cpp
  copc/build/copc_check.cpp
  copc/build/copc_builder.cpp)
# The C API entry points of the builder and the clip (ddbtBuildCopc, ddbtClipCopc), listed here so src/api/sources.cmake
# stays untouched by this area.
list(APPEND DDBT_SOURCES api/build_copc_api.cpp api/clip_api.cpp)
# The key arithmetic must round as PDAL's: no contraction in the per-target loops, and no LTO
# (with LTO the per-file flag is lost when the code is inlined at link time).
if(NOT MSVC)
  set_source_files_properties(copc/build/kernels.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-fno-lto")
  # The clip rule is evaluated in double precision as written, on every compiler and CPU (no fused
  # multiply-add): a point on the face of a box is inside or outside the same way everywhere.
  set_source_files_properties(copc/build/clip_volumes.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-fno-lto")
endif()
