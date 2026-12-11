cmake_minimum_required(VERSION 3.20)
project(rusty_mujoco)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(DIRECTORY models scenes
  DESTINATION share/${PROJECT_NAME}
)

# In a source tree the model points at the neighbouring description package. An
# install prefix has a different layout, so the installed copy carries its own
# meshes and a rewritten relative meshdir. This runs at install time so a
# regenerated model is picked up without a reconfigure.
install(DIRECTORY ../rusty_description/meshes
  DESTINATION share/${PROJECT_NAME}
)
install(CODE [=[
  set(model "${CMAKE_INSTALL_PREFIX}/share/rusty_mujoco/models/rusty.xml")
  file(READ "${model}" text)
  string(REPLACE "meshdir=\"../../rusty_description/meshes\"" "meshdir=\"../meshes\"" text "${text}")
  file(WRITE "${model}" "${text}")
]=])

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
