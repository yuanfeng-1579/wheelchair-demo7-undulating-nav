# Project-local compatibility for ROS 2 Humble rosidl_adapter 3.1.9.
# Upstream file(STRINGS) without ENCODING splits non-ASCII path characters.
# Keep .msg as the only source of truth; do not modify the ROS installation.
# The build-local derivative retains the upstream Apache-2.0 header.
include_guard(GLOBAL)
set(_lidar3d_adapter_source "${rosidl_adapter_DIR}/rosidl_adapt_interfaces.cmake")
file(READ "${_lidar3d_adapter_source}" _lidar3d_adapter_text)
set(_lidar3d_old_read [=[file(STRINGS "${idl_output}" idl_tuples)]=])
set(_lidar3d_utf8_read [=[file(STRINGS "${idl_output}" idl_tuples ENCODING UTF-8)]=])
string(REPLACE "${_lidar3d_old_read}" "${_lidar3d_utf8_read}"
  _lidar3d_adapter_patched "${_lidar3d_adapter_text}")
if(_lidar3d_adapter_text STREQUAL _lidar3d_adapter_patched)
  string(FIND "${_lidar3d_adapter_text}" "${_lidar3d_utf8_read}" _lidar3d_fixed_index)
  if(_lidar3d_fixed_index EQUAL -1)
    message(FATAL_ERROR "Unrecognized rosidl_adapter helper; review UTF-8 compatibility before building")
  endif()
  # An upstream version which already declares UTF-8 needs no override.
  return()
endif()
set(_lidar3d_adapter_local "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapt_interfaces_utf8.cmake")
file(WRITE "${_lidar3d_adapter_local}" "${_lidar3d_adapter_patched}")
file(SHA256 "${_lidar3d_adapter_source}" _lidar3d_adapter_sha256)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter_provenance.txt"
  "source=${_lidar3d_adapter_source}\nsha256=${_lidar3d_adapter_sha256}\nchange=file(STRINGS) ENCODING UTF-8\n")
include("${_lidar3d_adapter_local}")
message(STATUS "lidar3d: preserve UTF-8 paths in build-local rosidl_adapter helper")
