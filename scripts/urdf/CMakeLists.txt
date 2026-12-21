# SPDX-License-Identifier: Apache-2.0

if(CONFIG_MAMBO_URDF)
  set(MAMBO_URDF_FILE
      "${APPLICATION_SOURCE_DIR}/robot.urdf"
      CACHE FILEPATH "Expanded URDF for the Mambo model generator")
  set(_model_args --urdf "${MAMBO_URDF_FILE}")
  set(_model_deps "${MAMBO_URDF_FILE}" frames.py)
endif()
set(_bindings "${CMAKE_CURRENT_SOURCE_DIR}/../../dts/bindings")
file(GLOB_RECURSE _providers CONFIGURE_DEPENDS "${_bindings}/*.gen.py")
set(_header "${ZEPHYR_BINARY_DIR}/include/generated/mambo/urdf_generated.h")
set(_edt "${ZEPHYR_BINARY_DIR}/edt.pickle")

add_custom_command(
  OUTPUT "${_header}"
  COMMAND "${PYTHON_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/generate.py" --zephyr-base
          "${ZEPHYR_BASE}" --edt "${_edt}" ${_model_args} --out "${_header}"
  DEPENDS "${_edt}" generate.py ${_model_deps} ${_providers}
  COMMENT "Generating Mambo device models"
  VERBATIM)
add_custom_target(mambo_urdf_header DEPENDS "${_header}")
add_dependencies(zephyr_generated_headers mambo_urdf_header)
