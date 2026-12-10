
# CppModel 0.8+ ships a shared library with a CMake package; it carries its own
# OpenSSL/zlib/websocket dependencies, so nothing platform-specific is linked here.
list(APPEND CMAKE_PREFIX_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../dependencies)
find_package(cppmodel 0.8 REQUIRED)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/../algorithms/first-order
    ${CMAKE_CURRENT_SOURCE_DIR}/../algorithms/pid-controller
    ${CMAKE_CURRENT_SOURCE_DIR}/../algorithms/line-cruise-control
)

# Requirement coverage files are written here (the library doesn't create the folders)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/requirements ${CMAKE_BINARY_DIR}/requirements-negative)

# add_simulation_test(<name> <sources...>)
# Creates an executable from the given sources, links CppModel, copies its
# shared library next to the executable, and registers it as a ctest.
function(add_simulation_test name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE cppmodel::cppmodel)
    if (UNIX AND NOT APPLE)
        target_link_libraries(${name} PRIVATE m)
    endif()
    cppmodel_deploy_runtime(${name})
    add_test(NAME Simulation${name} COMMAND ${name})
    # Each test writes its requirement coverage to its own file, so parallel runs don't clash
    set_tests_properties(Simulation${name} PROPERTIES
        ENVIRONMENT "CPPMODEL_REQUIREMENTS_FILE=${CMAKE_BINARY_DIR}/requirements/Simulation${name}.json")
endfunction()

# ---- Tests ----

add_simulation_test(CPidSystemSim
    CPidSystemSim.c
    ../algorithms/first-order/CFirstOrder.c
    ../algorithms/pid-controller/CPid.c
)

add_simulation_test(CppPidSystemSim
    CppPidSystemSim.cpp
    ../algorithms/first-order/FirstOrder.cpp
    ../algorithms/pid-controller/PIDController.cpp
)

add_simulation_test(CLineCruiseSim
    CLineCruiseSim.c
    models/CLineCarModel.c
    ../algorithms/line-cruise-control/CLineCruise.c
    ../algorithms/pid-controller/CPid.c
)

# ---- Negative tests ----
# Each runs a simulation with an input document that breaks one or more
# requirements, proving its verification rules can fail. They pass only when
# the simulation fails (WILL_FAIL); their coverage goes to a separate folder.

# add_negative_test(<name> <simulation> <inputs file>)
function(add_negative_test name simulation inputs)
    add_test(NAME Negative${name}
             COMMAND ${simulation} --inputs ${CMAKE_CURRENT_SOURCE_DIR}/inputs/${inputs})
    set_tests_properties(Negative${name} PROPERTIES
        WILL_FAIL TRUE
        ENVIRONMENT "CPPMODEL_REQUIREMENTS_FILE=${CMAKE_BINARY_DIR}/requirements-negative/Negative${name}.json")
endfunction()

# PID-PERF-001, PID-PERF-002: P-only control with a low gain never reaches the setpoint
add_negative_test(CPidSlowGains CPidSystemSim pid-slow-gains.json)
add_negative_test(CppPidSlowGains CppPidSystemSim pid-slow-gains.json)
# LCC-SAF-001 (and LCC-PERF-003): cruise control can't slow down, so the car loses the line in the tight curve
add_negative_test(LineCruiseNoSlowdown CLineCruiseSim line-cruise-no-slowdown.json)
# LCC-PERF-002 (and the scenario 2 rule): at half power the car doesn't finish in time, and keeps the line without cruise control
add_negative_test(LineCruiseLowPower CLineCruiseSim line-cruise-low-power.json)
# LCC-PERF-003: the car brakes too little for the tight curve, but keeps the line and finishes in time
add_negative_test(LineCruiseLateBraking CLineCruiseSim line-cruise-late-braking.json)

# ---- Documentation ----
# PublishDocs checks the MkDocs project at the repository root (mkdocs.yml and docs/)
# and, without --check, publishes it to the workspace's documentation (see Linux CI).
add_executable(PublishDocs ../tools/PublishDocs.c)
target_link_libraries(PublishDocs PRIVATE cppmodel::cppmodel)
cppmodel_deploy_runtime(PublishDocs)
if (EXISTS ${CMAKE_SOURCE_DIR}/mkdocs.yml)
    # Every relative link and image must resolve inside docs/; needs no sign-in
    add_test(NAME DocsCheck
             COMMAND PublishDocs --project Control-System-Algorithms --docs ${CMAKE_SOURCE_DIR} --check)
endif()
