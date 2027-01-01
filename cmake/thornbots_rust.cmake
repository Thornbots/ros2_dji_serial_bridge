# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

# thornbots_rust_nodes(NODES <bin>... [OWN_INTERFACES] [CRATE_DIR <dir>])
#
# Builds the crate in rust/ with cargo, installs the named binaries to lib/<package> and, with
# BUILD_TESTING, registers its cargo tests, rustfmt and clippy. OWN_INTERFACES: the crate uses
# messages this package itself generates. Sets THORNBOTS_RUST_BIN_DIR, where the binaries are
# built, for tests that run them. Design: the dji_serial_bridge README, "Rust nodes".
function(thornbots_rust_nodes)
  cmake_parse_arguments(ARG "OWN_INTERFACES" "CRATE_DIR" "NODES" ${ARGN})
  if(NOT ARG_CRATE_DIR)
    set(ARG_CRATE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/rust")
  endif()
  # Ubuntu's plain cargo is too old, and its versioned ones are not on PATH.
  find_program(THORNBOTS_CARGO cargo HINTS /usr/lib/rust-1.97/bin)
  if(NOT THORNBOTS_CARGO)
    message(FATAL_ERROR "Rust is missing: apt-get install cargo-1.97 rustc-1.97 rustfmt-1.97 rust-1.97-clippy")
  endif()
  get_filename_component(toolchain "${THORNBOTS_CARGO}" DIRECTORY)

  set(ament_path "$ENV{AMENT_PREFIX_PATH}")
  if(ARG_OWN_INTERFACES)
    # Cargo finds messages through AMENT_PREFIX_PATH, and ours are not installed yet.
    set(stage "${CMAKE_CURRENT_BINARY_DIR}/rust_prefix")
    file(MAKE_DIRECTORY "${stage}/share/${PROJECT_NAME}")
    file(CREATE_LINK "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_rs/${PROJECT_NAME}/rust"
      "${stage}/share/${PROJECT_NAME}/rust" SYMBOLIC)
    file(CREATE_LINK "${CMAKE_CURRENT_BINARY_DIR}" "${stage}/lib" SYMBOLIC)
    set(ament_path "${stage}:${ament_path}")
  endif()

  set(target_dir "${CMAKE_CURRENT_BINARY_DIR}/rust_target")
  set(cargo_env ${CMAKE_COMMAND} -E env
    "PATH=${toolchain}:$ENV{PATH}" "AMENT_PREFIX_PATH=${ament_path}" "CARGO_TARGET_DIR=${target_dir}")
  set(THORNBOTS_RUST_BIN_DIR "${target_dir}/release" PARENT_SCOPE)
  # Cargo decides what is stale, so always run it.
  add_custom_target(${PROJECT_NAME}_rust ALL
    COMMAND ${cargo_env} "${THORNBOTS_CARGO}" build --release --locked --bins
    WORKING_DIRECTORY "${ARG_CRATE_DIR}"
    COMMENT "Building ${PROJECT_NAME}'s Rust nodes"
    VERBATIM)
  if(ARG_OWN_INTERFACES)
    add_dependencies(${PROJECT_NAME}_rust ${PROJECT_NAME})
  endif()
  foreach(node ${ARG_NODES})
    install(PROGRAMS "${target_dir}/release/${node}" DESTINATION lib/${PROJECT_NAME})
  endforeach()

  if(BUILD_TESTING)
    add_test(NAME rust_tests
      COMMAND ${cargo_env} "${THORNBOTS_CARGO}" test --release --locked --workspace
      WORKING_DIRECTORY "${ARG_CRATE_DIR}")
    set_tests_properties(rust_tests PROPERTIES TIMEOUT 900)
    if(EXISTS "${toolchain}/cargo-fmt" AND EXISTS "${toolchain}/cargo-clippy")
      add_test(NAME rust_fmt
        COMMAND ${cargo_env} "${THORNBOTS_CARGO}" fmt --all --check
        WORKING_DIRECTORY "${ARG_CRATE_DIR}")
      add_test(NAME rust_clippy
        COMMAND ${cargo_env} "${THORNBOTS_CARGO}" clippy --release --locked --workspace --all-targets -- -D warnings
        WORKING_DIRECTORY "${ARG_CRATE_DIR}")
      set_tests_properties(rust_clippy PROPERTIES TIMEOUT 900)
    else()
      message(STATUS "rustfmt or clippy is missing: not registering their tests")
    endif()
  endif()
endfunction()
