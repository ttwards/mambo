# SPDX-License-Identifier: Apache-2.0

set(MAMBO_URDF_FILE
    "${APPLICATION_SOURCE_DIR}/robot.urdf"
    CACHE FILEPATH "Expanded URDF for the Mambo model generator")
set(_app "${APPLICATION_SOURCE_DIR}/urdf.py")
set(_bindings "${CMAKE_CURRENT_SOURCE_DIR}/../../dts/bindings")
file(GLOB_RECURSE _providers CONFIGURE_DEPENDS "${_bindings}/*.gen.py")
set(_header "${ZEPHYR_BINARY_DIR}/include/generated/mambo/urdf_generated.h")
set(_edt "${ZEPHYR_BINARY_DIR}/edt.pickle")

add_custom_command(
  OUTPUT "${_header}"
  COMMAND
    "${PYTHON_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/generate.py" --zephyr-base
    "${ZEPHYR_BASE}" --edt "${_edt}" --urdf "${MAMBO_URDF_FILE}" --app "${_app}" --out "${_header}"
  DEPENDS "${_app}" "${_edt}" "${MAMBO_URDF_FILE}" generate.py frames.py ${_providers}
  COMMENT "Generating Mambo URDF models"
  VERBATIM)
add_custom_target(mambo_urdf_header DEPENDS "${_header}")
add_dependencies(zephyr_generated_headers mambo_urdf_header)
