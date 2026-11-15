# Locates the LUCID ArenaSDK (a vendor download, not an apt package).
#
# Defines ArenaSDK_FOUND and, when found, the imported target ArenaSDK::ArenaSDK.
#
# Search order:
#   1. ARENA_SDK_ROOT, as a CMake variable or an environment variable
#   2. the directory the SDK installer registers in /etc/ld.so.conf.d/Arena_SDK.conf
#   3. /opt/ArenaSDK*

set(_arena_sdk_roots "")
if(ARENA_SDK_ROOT)
  list(APPEND _arena_sdk_roots "${ARENA_SDK_ROOT}")
endif()
if(DEFINED ENV{ARENA_SDK_ROOT})
  list(APPEND _arena_sdk_roots "$ENV{ARENA_SDK_ROOT}")
endif()
if(EXISTS "/etc/ld.so.conf.d/Arena_SDK.conf")
  # The first line is <root>/lib64 on x86-64 and <root>/lib on ARM64.
  file(STRINGS "/etc/ld.so.conf.d/Arena_SDK.conf" _arena_sdk_conf_lines)
  if(_arena_sdk_conf_lines)
    list(GET _arena_sdk_conf_lines 0 _arena_sdk_library_dir)
    get_filename_component(_arena_sdk_conf_root "${_arena_sdk_library_dir}" DIRECTORY)
    list(APPEND _arena_sdk_roots "${_arena_sdk_conf_root}")
  endif()
endif()
file(GLOB _arena_sdk_opt_roots "/opt/ArenaSDK*" "/opt/ArenaSDK*/ArenaSDK_Linux*")
list(APPEND _arena_sdk_roots ${_arena_sdk_opt_roots})

find_path(ArenaSDK_INCLUDE_DIR
  NAMES ArenaApi.h
  HINTS ${_arena_sdk_roots}
  PATH_SUFFIXES include/Arena)

find_path(ArenaSDK_GENICAM_INCLUDE_DIR
  NAMES GenICam.h
  HINTS ${_arena_sdk_roots}
  PATH_SUFFIXES GenICam/library/CPP/include)

find_library(ArenaSDK_ARENA_LIBRARY
  NAMES arena
  HINTS ${_arena_sdk_roots}
  PATH_SUFFIXES lib64 lib)

find_library(ArenaSDK_GENTL_LIBRARY
  NAMES gentl
  HINTS ${_arena_sdk_roots}
  PATH_SUFFIXES lib64 lib)

# The GenICam libraries carry the compiler and version in their file names, for example
# libGCBase_gcc54_v3_3_LUCID.so, so they are found by pattern.
set(_arena_sdk_genicam_library_globs "")
foreach(_arena_sdk_root IN LISTS _arena_sdk_roots)
  list(APPEND _arena_sdk_genicam_library_globs
    "${_arena_sdk_root}/GenICam/library/lib/Linux64_*/libGCBase_gcc*.so"
    "${_arena_sdk_root}/GenICam/library/lib/Linux64_*/libGenApi_gcc*.so")
endforeach()
if(_arena_sdk_genicam_library_globs)
  file(GLOB ArenaSDK_GENICAM_LIBRARIES ${_arena_sdk_genicam_library_globs})
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(ArenaSDK
  REQUIRED_VARS
    ArenaSDK_ARENA_LIBRARY
    ArenaSDK_GENTL_LIBRARY
    ArenaSDK_GENICAM_LIBRARIES
    ArenaSDK_INCLUDE_DIR
    ArenaSDK_GENICAM_INCLUDE_DIR)

if(ArenaSDK_FOUND AND NOT TARGET ArenaSDK::ArenaSDK)
  add_library(ArenaSDK::ArenaSDK INTERFACE IMPORTED)
  set_target_properties(ArenaSDK::ArenaSDK PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${ArenaSDK_INCLUDE_DIR};${ArenaSDK_GENICAM_INCLUDE_DIR}"
    INTERFACE_LINK_LIBRARIES
      "${ArenaSDK_ARENA_LIBRARY};${ArenaSDK_GENTL_LIBRARY};${ArenaSDK_GENICAM_LIBRARIES}"
    # The GenICam headers refuse compilers newer than the one they were released with unless
    # this is defined.
    INTERFACE_COMPILE_DEFINITIONS "GENICAM_USER_ACCEPTS_ANY_COMPILER")
endif()

mark_as_advanced(
  ArenaSDK_ARENA_LIBRARY
  ArenaSDK_GENTL_LIBRARY
  ArenaSDK_GENICAM_LIBRARIES
  ArenaSDK_INCLUDE_DIR
  ArenaSDK_GENICAM_INCLUDE_DIR)
