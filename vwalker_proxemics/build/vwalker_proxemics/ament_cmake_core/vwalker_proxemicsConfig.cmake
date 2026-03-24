# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_vwalker_proxemics_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED vwalker_proxemics_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(vwalker_proxemics_FOUND FALSE)
  elseif(NOT vwalker_proxemics_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(vwalker_proxemics_FOUND FALSE)
  endif()
  return()
endif()
set(_vwalker_proxemics_CONFIG_INCLUDED TRUE)

# output package information
if(NOT vwalker_proxemics_FIND_QUIETLY)
  message(STATUS "Found vwalker_proxemics: 0.0.0 (${vwalker_proxemics_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'vwalker_proxemics' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${vwalker_proxemics_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(vwalker_proxemics_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${vwalker_proxemics_DIR}/${_extra}")
endforeach()
