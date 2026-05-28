# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_hid_sample_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED hid_sample_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(hid_sample_FOUND FALSE)
  elseif(NOT hid_sample_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(hid_sample_FOUND FALSE)
  endif()
  return()
endif()
set(_hid_sample_CONFIG_INCLUDED TRUE)

# output package information
if(NOT hid_sample_FIND_QUIETLY)
  message(STATUS "Found hid_sample: 0.0.0 (${hid_sample_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'hid_sample' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${hid_sample_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(hid_sample_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${hid_sample_DIR}/${_extra}")
endforeach()
