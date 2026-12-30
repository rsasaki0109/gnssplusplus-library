cmake_minimum_required(VERSION 3.14)
project(gnss_lib VERSION 0.7.0 LANGUAGES C CXX)

set(GNSSPP_CXX_STANDARD 20 CACHE STRING
    "C++ standard (use 17 with legacy Eigen 3.3 toolchains that reject C++20 rewritten comparisons)")
set(CMAKE_CXX_STANDARD ${GNSSPP_CXX_STANDARD})
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(MSVC OR (WIN32 AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang"))
    # MSVC portability: expose M_PI etc. from <cmath>, keep <windows.h>
    # from defining min/max macros that clash with std::min/std::max.
    # Also needed for Clang targeting the MSVC ABI/headers (e.g. the
    # build/clang-ninja config): CMAKE_CXX_COMPILER_ID is "Clang" there
    # (MSVC is false), but the toolchain still resolves <cmath>/<math.h>
    # to the MSVC STL headers, which gate M_PI on this same macro.
    add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
endif()
include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

if(EMSCRIPTEN)
    # Browser build (see wasm/README.md). The CLI tools report errors with C++
    # exceptions, so every C++ object uses native WebAssembly exception
    # handling; mixing it with the JS-based fallback across archives breaks
    # throw/catch at link time.
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fwasm-exceptions>)
    add_link_options(-fwasm-exceptions)
    set(GNSSPP_PYTHON_BINDINGS_DEFAULT OFF)
else()
    set(GNSSPP_PYTHON_BINDINGS_DEFAULT ON)
endif()

# Find necessary packages
# Eigen is header-only. A pip build (scikit-build-core sets SKBUILD) may run
# on a machine without it, so fall back to the Eigen 3.4.0 release headers and
# a minimal Eigen3Config.cmake that every find_package(Eigen3) below resolves.
if(SKBUILD)
    find_package(Eigen3 QUIET)
    if(NOT Eigen3_FOUND)
        set(GNSSPP_EIGEN_ROOT ${CMAKE_BINARY_DIR}/_deps/eigen)
        set(GNSSPP_EIGEN_SOURCE ${GNSSPP_EIGEN_ROOT}/eigen-3.4.0)
        if(NOT EXISTS ${GNSSPP_EIGEN_SOURCE}/Eigen/Core)
            message(STATUS "Eigen3 not found; downloading Eigen 3.4.0 headers")
            file(DOWNLOAD
                https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
                ${GNSSPP_EIGEN_ROOT}/eigen-3.4.0.tar.gz
                EXPECTED_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
                TLS_VERIFY ON)
            file(ARCHIVE_EXTRACT
                INPUT ${GNSSPP_EIGEN_ROOT}/eigen-3.4.0.tar.gz
                DESTINATION ${GNSSPP_EIGEN_ROOT})
        endif()
        file(WRITE ${GNSSPP_EIGEN_ROOT}/Eigen3Config.cmake
"if(NOT TARGET Eigen3::Eigen)
    add_library(Eigen3::Eigen INTERFACE IMPORTED)
    set_target_properties(Eigen3::Eigen PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES \"${GNSSPP_EIGEN_SOURCE}\")
endif()
set(EIGEN3_INCLUDE_DIR \"${GNSSPP_EIGEN_SOURCE}\")
set(EIGEN3_INCLUDE_DIRS \"${GNSSPP_EIGEN_SOURCE}\")
")
        file(WRITE ${GNSSPP_EIGEN_ROOT}/Eigen3ConfigVersion.cmake
"set(PACKAGE_VERSION 3.4.0)
set(PACKAGE_VERSION_COMPATIBLE TRUE)
")
        set(Eigen3_DIR ${GNSSPP_EIGEN_ROOT} CACHE PATH "Eigen3 config directory" FORCE)
    endif()
endif()
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(Doxygen QUIET)
option(GNSSPP_BUILD_PYTHON_BINDINGS "Build the optional pybind11 Python module"
    ${GNSSPP_PYTHON_BINDINGS_DEFAULT})
if(GNSSPP_BUILD_PYTHON_BINDINGS)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG REQUIRED)
endif()
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(nav_msgs QUIET)
find_package(std_msgs QUIET)
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)
find_package(GTSAM QUIET CONFIG PATHS /usr/local/lib/cmake/GTSAM)
if(GTSAM_FOUND)
    message(STATUS "GTSAM found; enabling optional FGO GTSAM backend")
else()
    message(STATUS "GTSAM not found; optional FGO GTSAM backend disabled")
endif()
# GNSSPP_HAS_GTSAM (compile definition, exported PUBLIC below) gates all
# GTSAM-dependent code (see src/algorithms/fgo_gtsam_backend.cpp and the
# FGOProcessor::optimizeProblem backend selector in src/algorithms/fgo.cpp).
# A build without GTSAM_FOUND is unchanged: FGOBackend::GTSAM silently falls
# back to the native Eigen backend.
option(GNSSPP_USE_CHOLMOD "Use CHOLMOD for optional FGO sparse covariance solves" ON)
if(GNSSPP_USE_CHOLMOD)
    find_path(CHOLMOD_INCLUDE_DIR
        NAMES cholmod.h
        PATH_SUFFIXES suitesparse)
    find_library(CHOLMOD_LIBRARY NAMES cholmod)
    if(CHOLMOD_INCLUDE_DIR AND CHOLMOD_LIBRARY)
        message(STATUS "CHOLMOD found; enabling optional FGO covariance solver")
    else()
        message(STATUS "CHOLMOD not found; using Eigen sparse covariance solver")
    endif()
else()
    message(STATUS "CHOLMOD disabled; using Eigen sparse covariance solver")
endif()
option(MADOCALIB_PARITY_LINK "Link external MADOCALIB C sources for opt-in parity oracle tests" OFF)
option(
    MADOCALIB_PARITY_ORACLE
    "Enable the full MADOCALIB C++ oracle wrapper (disable for bridge-only parity runs)"
    ON)
set(MADOCALIB_ROOT_DIR
    ""
    CACHE PATH "Path to the MADOCALIB checkout root")

# Vendored third-party libraries.
# These are built as STATIC sub-targets and consumed by gnss_lib through
# the libgnss++/iers/ wrapper API (see include/libgnss++/iers/).
add_subdirectory(third_party/sofa)
add_subdirectory(third_party/ginan-iers2010)

# List source files for the main library
set(GNSS_SOURCES
    src/gnss.cpp
    src/io/android_raw_gnss.cpp
    src/io/bds_ppp_b2b.cpp
    src/io/galileo_has.cpp
    src/io/imu.cpp
    src/io/ntrip.cpp
    src/io/rinex.cpp
    src/io/rinex4.cpp
    src/io/rtcm.cpp
    src/io/rtcm_encode.cpp
    src/io/rtcm_decode_observation.cpp
    src/io/rtcm_decode_nav.cpp
    src/io/rtcm_reader.cpp
    src/io/rtcm_stream.cpp
    src/io/observation_epoch_assembler.cpp
    src/io/ubx.cpp
    src/io/ubx_nav_decode.cpp
    src/io/qzss_l6.cpp
    src/io/madoca_l6.cpp
    src/io/madoca_l6d.cpp
    src/core/solution.cpp
    src/core/types.cpp
    src/core/glonass_provenance.cpp
    src/models/city_model.cpp
    src/signal/beidou_b1c.cpp
    src/signal/galileo_e1.cpp
    src/signal/gps_l1ca.cpp
    src/signal/l1_satellites.cpp
    src/signal/nav_message.cpp
    src/signal/receiver_model.cpp
    src/signal/receiver_track.cpp
    src/signal/signal_simulator.cpp
    src/signal/software_receiver.cpp
    src/signal/spoofing_monitor.cpp
    src/fusion/antenna_phase_map.cpp
    src/fusion/multi_antenna_attitude.cpp
    src/fusion/multi_antenna_diagnosis.cpp
    src/fusion/multi_antenna_inertial.cpp
    src/fusion/velocity_alignment.cpp
    src/signal/interference_filter.cpp
    src/fusion/attitude.cpp
    src/fusion/mechanization.cpp
    src/fusion/preintegration.cpp
    src/fusion/tight_coupling_processor.cpp
    src/fusion/fusion_process_noise.cpp
    src/fusion/fusion_measurement.cpp
    src/fusion/fusion_update.cpp
    src/fusion/fusion_initialization.cpp
    src/fusion/direction_evidence.cpp
    src/fusion/fusion_processor.cpp
    src/fusion/online_rtk_imu.cpp
    src/fusion/rtk_imu_fusion.cpp
    src/algorithms/rtk_base_alignment.cpp
    src/algorithms/rtk_presets.cpp
    src/fusion/dd_imu_bridge.cpp
    src/algorithms/ppp_ar.cpp
    src/algorithms/ppp_atmosphere.cpp
    src/algorithms/ppp_clas.cpp
    src/algorithms/ppp_clas_slip.cpp
    src/algorithms/ppp_clas_measurements.cpp
    src/algorithms/ppp_clas_update_diag.cpp
    src/algorithms/ppp_clas_diagnostics.cpp
    src/algorithms/ppp_clas_dd.cpp
    src/algorithms/ppp_clas_dd_scaffold.cpp
    src/algorithms/ppp_clas_sd.cpp
    src/algorithms/ppp_osr.cpp
    src/algorithms/ppp_clas_osr_continuity.cpp
    src/algorithms/ppp_wlnl.cpp
    src/algorithms/ppp_clas_epoch.cpp
    src/algorithms/ppp_env_overrides.cpp
    src/algorithms/madoca_core.cpp
    src/algorithms/madoca_parity.cpp
    src/algorithms/madocalib_oracle.cpp
    src/algorithms/madocalib_bridge.cpp
    src/algorithms/ppp.cpp
    src/algorithms/ppp_ambiguity.cpp
    src/algorithms/ppp_corrections.cpp
    src/algorithms/ppp_measurement.cpp
    src/algorithms/ppp_observations.cpp
    src/algorithms/ppp_products.cpp
    src/algorithms/ppp_state.cpp
    src/iers/earth_rotation.cpp
    src/iers/tides.cpp
    src/iers/ephemeris.cpp
    src/iers/eop_table.cpp
    src/iers/sub_daily_eop.cpp
)

# RTK/SPP/LAMBDA sources are shared by the solver support archive and the
# optimized runtime archive. They are compiled exactly once, as an OBJECT
# library, and packaged into both static archives so the two targets cannot
# silently drift apart when a solver source is added or removed.
set(GNSS_RTK_RUNTIME_SOURCES
    src/algorithms/rtk_ar_selection.cpp
    src/algorithms/rtk_ar_evaluation.cpp
    src/algorithms/nlos_weights.cpp
    src/algorithms/float_trust_policy.cpp
    src/algorithms/rtk_adaptive_noise.cpp
    src/algorithms/rtk_measurement.cpp
    src/algorithms/rtk_selection.cpp
    src/algorithms/rtk_cmc_reference.cpp
    src/algorithms/rtk_cp_pr_gate.cpp
    src/algorithms/rtk_ddpr_anchor.cpp
    src/algorithms/rtk_update.cpp
    src/algorithms/rtk_ins_time_update.cpp
    src/algorithms/rtk_carrier_prior.cpp
    src/algorithms/rtk_carrier_prior_epoch.cpp
    src/algorithms/rtk_road_height.cpp
    src/algorithms/road_height_map.cpp
    src/algorithms/rtk_covariance_consistency.cpp
    src/algorithms/rtk_fix_consistency.cpp
    src/algorithms/rtk_tdcp_diagnostics.cpp
    src/algorithms/rtk_validation.cpp
    src/algorithms/forward_backward.cpp
    src/algorithms/integrity_consensus.cpp
    src/algorithms/rtk.cpp
    src/algorithms/rtk_state.cpp
    src/algorithms/rtk_satellites.cpp
    src/algorithms/rtk_bias.cpp
    src/algorithms/rtk_fallback.cpp
    src/algorithms/rtk_epoch.cpp
    src/algorithms/rtk_filter.cpp
    src/algorithms/rtk_ar_leave_out.cpp
    src/algorithms/rtk_ar_resolve.cpp
    src/algorithms/rtk_ar_validate.cpp
    src/algorithms/spp.cpp
    src/algorithms/spp_fault_exclusion.cpp
    src/algorithms/barometer_height.cpp
    src/algorithms/spp_velocity.cpp
    src/algorithms/canyon_positioning.cpp
    src/algorithms/city_particle_filter.cpp
    src/algorithms/carrier_velocity.cpp
    src/algorithms/carrier_track.cpp
    src/algorithms/phase_coherence.cpp
    src/algorithms/code_differential.cpp
    src/algorithms/raw_p_seed.cpp
    src/algorithms/lambda.cpp
    src/core/navigation.cpp
    src/core/precise_products.cpp
    src/core/ssr_products.cpp
    src/core/ionex_dcb_products.cpp
    src/core/observation.cpp
)

# Solver-only sources layered on top of the shared RTK runtime objects.
# Tests and the FGO applications intentionally use this archive.
set(GNSS_SOLVER_SOURCES
    src/algorithms/fgo_ddpr_gnc.cpp
    src/algorithms/fgo.cpp
    src/algorithms/fgo_problems.cpp
    src/algorithms/base_pseudorange_compensation.cpp
    src/algorithms/phase126_raw_base_compound.cpp
    src/algorithms/phase127_glonass_channel_provenance.cpp
    src/algorithms/phase128_glonass_provenance.cpp
    src/algorithms/source_pseudorange_miss_mask.cpp
    src/algorithms/fgo_shadows.cpp
    src/algorithms/pdc_state_bridge.cpp
    src/algorithms/ppp_env_overrides.cpp
    src/algorithms/fgo_tc_frontend.cpp
    src/algorithms/fgo_tc_ambiguity.cpp
    src/algorithms/fgo_tc.cpp
    src/algorithms/fgo_tc_batch_frontend.cpp
    src/algorithms/fgo_tc_rtcm.cpp
    src/algorithms/fgo_tc_batch.cpp
)

# Production RTK applications must not inherit solver-archive extras such as
# FGO.  Keep FGO in gnss_lib_solvers, while packaging the online RTK/SPP/LAMBDA
# path as its own optimized archive so the documented per-epoch runtime budget
# is meaningful.
# Create the main library
add_library(gnss_lib STATIC ${GNSS_SOURCES})
target_include_directories(gnss_lib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(gnss_lib PUBLIC Eigen3::Eigen)
# IERS wrappers: SOFA + ginan-iers2010 are PRIVATE so the vendor types
# (e.g. iauPV vector types, the iers2010:: namespace) do not leak into
# the public libgnss++ API. Public consumers see only the wrappers in
# include/libgnss++/iers/.
target_link_libraries(gnss_lib PRIVATE sofa ginan_iers2010)

if(MADOCALIB_PARITY_LINK)
    set(MADOCALIB_SRC_DIR "${MADOCALIB_ROOT_DIR}/src")
    if(NOT EXISTS "${MADOCALIB_SRC_DIR}/rtklib.h")
        message(FATAL_ERROR "MADOCALIB source tree not found: ${MADOCALIB_SRC_DIR}")
    endif()

    add_library(madocalib STATIC
        ${MADOCALIB_SRC_DIR}/rtkcmn.c
        ${MADOCALIB_SRC_DIR}/rinex.c
        ${MADOCALIB_SRC_DIR}/rtkpos.c
        ${MADOCALIB_SRC_DIR}/postpos.c
        ${MADOCALIB_SRC_DIR}/solution.c
        ${MADOCALIB_SRC_DIR}/lambda.c
        ${MADOCALIB_SRC_DIR}/geoid.c
        ${MADOCALIB_SRC_DIR}/sbas.c
        ${MADOCALIB_SRC_DIR}/preceph.c
        ${MADOCALIB_SRC_DIR}/pntpos.c
        ${MADOCALIB_SRC_DIR}/ephemeris.c
        ${MADOCALIB_SRC_DIR}/options.c
        ${MADOCALIB_SRC_DIR}/ppp.c
        ${MADOCALIB_SRC_DIR}/ppp_ar.c
        ${MADOCALIB_SRC_DIR}/ppp_iono.c
        ${MADOCALIB_SRC_DIR}/rtcm.c
        ${MADOCALIB_SRC_DIR}/rtcm2.c
        ${MADOCALIB_SRC_DIR}/rtcm3.c
        ${MADOCALIB_SRC_DIR}/rtcm3e.c
        ${MADOCALIB_SRC_DIR}/ionex.c
        ${MADOCALIB_SRC_DIR}/tides.c
        ${MADOCALIB_SRC_DIR}/mdccssr.c
        ${MADOCALIB_SRC_DIR}/mdciono.c
    )
    target_include_directories(madocalib
        PUBLIC
            $<BUILD_INTERFACE:${MADOCALIB_SRC_DIR}>
    )
    target_compile_definitions(madocalib
        PRIVATE
            TRACE
            ENAGLO
            ENAQZS
            ENAGAL
            ENACMP
            ENAIRN
            NFREQ=5
            NEXOBS=5
    )
    target_link_libraries(madocalib PUBLIC Threads::Threads)
    if(WIN32)
        # The Visual Studio generator defines WIN32 implicitly, but Ninja with
        # MSVC does not. MADOCALIB uses this spelling (rather than _WIN32) to
        # select its Win32 headers and synchronization implementation. The
        # native oracle wrapper includes the same upstream header.
        target_compile_definitions(madocalib PRIVATE WIN32)
        target_compile_definitions(gnss_lib PRIVATE WIN32)
        # rtkcmn.c tickget() calls timeGetTime.
        target_link_libraries(madocalib PUBLIC winmm)
    else()
        # libm is implicit in the MSVC CRT; an explicit m.lib breaks the link.
        target_link_libraries(madocalib PUBLIC m)
    endif()
    if(UNIX AND NOT APPLE)
        target_link_libraries(madocalib PUBLIC rt)
    endif()

    target_include_directories(gnss_lib PRIVATE ${MADOCALIB_SRC_DIR})
    target_compile_definitions(gnss_lib
        PUBLIC
            GNSSPP_HAS_MADOCALIB_BRIDGE=1
        PRIVATE
            TRACE
            ENAGLO
            ENAQZS
            ENAGAL
            ENACMP
            ENAIRN
            NFREQ=5
            NEXOBS=5
            "GNSSPP_MADOCALIB_ROOT=\"${MADOCALIB_ROOT_DIR}\""
    )
    if(MADOCALIB_PARITY_ORACLE)
        target_compile_definitions(gnss_lib PUBLIC GNSSPP_HAS_MADOCALIB_ORACLE=1)
    else()
        target_compile_definitions(gnss_lib PUBLIC GNSSPP_HAS_MADOCALIB_ORACLE=0)
    endif()
    target_compile_definitions(gnss_lib PRIVATE GNSSPP_HAS_MADOCALIB_TIDE=1)
    target_link_libraries(gnss_lib PUBLIC madocalib)
    if(MSVC)
        # Optimizing the C oracle wrapper can make cl.exe consume more than
        # 20 GiB even though the wrapper is not runtime-hot. Keep Windows
        # parity builds locally repeatable without changing solver code.
        set_source_files_properties(
            src/algorithms/madocalib_oracle.cpp
            PROPERTIES COMPILE_OPTIONS "/Od")
    endif()
else()
    target_compile_definitions(gnss_lib
        PUBLIC
            GNSSPP_HAS_MADOCALIB_BRIDGE=0
            GNSSPP_HAS_MADOCALIB_ORACLE=0)
endif()

# The RTK/SPP/LAMBDA runtime path is compiled once at -O2 and packaged into
# both static archives below. (Historically the solver archive was -O0 for
# debuggability, which made kinematic runs ~2.3x slower; -O2 output is
# byte-identical on the CLAS kinematic parity runs.)
add_library(gnss_rtk_core OBJECT ${GNSS_RTK_RUNTIME_SOURCES})
if(MSVC)
    target_compile_options(gnss_rtk_core PRIVATE /O2)
else()
    target_compile_options(gnss_rtk_core PRIVATE -O2)
endif()
target_include_directories(gnss_rtk_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(gnss_rtk_core PUBLIC Eigen3::Eigen)
if(CHOLMOD_INCLUDE_DIR AND CHOLMOD_LIBRARY)
    target_include_directories(gnss_rtk_core PRIVATE ${CHOLMOD_INCLUDE_DIR})
    target_compile_definitions(gnss_rtk_core PRIVATE GNSSPP_HAS_CHOLMOD=1)
    target_link_libraries(gnss_rtk_core PRIVATE ${CHOLMOD_LIBRARY})
endif()

# Production runtime archive: the online RTK/SPP/LAMBDA path only.
add_library(gnss_rtk_runtime STATIC $<TARGET_OBJECTS:gnss_rtk_core>)
target_include_directories(gnss_rtk_runtime PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# Runtime navigation/SSR and RTK objects also use types and environment helpers
# defined in gnss_lib. Declare that dependency so single-pass static linkers
# place gnss_lib after this archive, including for new online-only consumers.
target_link_libraries(gnss_rtk_runtime PUBLIC gnss_lib Eigen3::Eigen)

# Solver support archive: the shared runtime objects plus FGO. The historical
# target name "gnss_lib_noopt" referred to its old -O0 build; it is compiled
# at -O2 today, so the target is named for what it contains instead.
add_library(gnss_lib_solvers STATIC ${GNSS_SOLVER_SOURCES} $<TARGET_OBJECTS:gnss_rtk_core>)
target_include_directories(gnss_lib_solvers PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# The solver archive uses types and RINEX/environment helpers defined in
# gnss_lib.  Declare the dependency (as gnss_rtk_runtime does) so single-pass
# static linkers place gnss_lib after this archive instead of relying on some
# earlier object happening to pull the needed gnss_lib members in.
target_link_libraries(gnss_lib_solvers PUBLIC gnss_lib Eigen3::Eigen)
if(CHOLMOD_INCLUDE_DIR AND CHOLMOD_LIBRARY)
    target_include_directories(gnss_lib_solvers PRIVATE ${CHOLMOD_INCLUDE_DIR})
    target_compile_definitions(gnss_lib_solvers PRIVATE GNSSPP_HAS_CHOLMOD=1)
    target_link_libraries(gnss_lib_solvers PRIVATE ${CHOLMOD_LIBRARY})
endif()
if(GTSAM_FOUND)
    # fgo.cpp (FGOProcessor::optimizeProblem) lives in gnss_lib_solvers, so the
    # GTSAM backend TU and the gtsam link dependency must live here too, not
    # on gnss_lib, otherwise the backend-selector forward declaration in
    # fgo.cpp would be an unresolved symbol at link time.
    target_sources(gnss_lib_solvers PRIVATE src/algorithms/fgo_gtsam_backend.cpp src/algorithms/fgo_gtsam_fixed_lag.cpp)
    target_link_libraries(gnss_lib_solvers PUBLIC gtsam)
    target_compile_definitions(gnss_lib_solvers PUBLIC GNSSPP_HAS_GTSAM=1)
    if(MSVC)
        # gtsam.dll dllexports a handful of STL template instantiations that back
        # its Key containers (std::map<uint64,uint64>, std::vector<uint64>, ...).
        # Those same instantiations also appear as COMDAT symbols in our own
        # object files (e.g. fgo.obj), so every executable that links both
        # gnss_lib_solvers and gtsam hits LNK2005 "already defined". /FORCE:MULTIPLE
        # tells the linker to keep the first definition and drop the duplicates;
        # this is the standard GTSAM-on-Windows shared-build workaround and is
        # safe here because the colliding symbols are identical inline STL code.
        # Propagated as an INTERFACE option so every consumer (apps, tests) that
        # transitively links gtsam through gnss_lib_solvers inherits it.
        target_link_options(gnss_lib_solvers INTERFACE /FORCE:MULTIPLE)
    endif()
endif()

set(GNSS_INSTALL_TARGETS
    gnss_lib
    gnss_lib_solvers
    gnss_rtk_runtime
    sofa
    ginan_iers2010)
if(MADOCALIB_PARITY_LINK)
    list(APPEND GNSS_INSTALL_TARGETS madocalib)
endif()
install(
    # Note: sofa and ginan_iers2010 are PRIVATE link deps of gnss_lib but
    # must still appear in the same export set because static archives do
    # not carry their dependency closure — downstream consumers of an
    # installed libgnsspp::gnss_lib need the vendor symbols at link time.
    TARGETS ${GNSS_INSTALL_TARGETS}
    EXPORT libgnssppTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT Development
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT Development
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT Development
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
# The C++ SDK (static archives, headers, CMake/pkg-config files) is the
# "Development" component so the pip wheel (pyproject.toml), which installs
# only the "Unspecified" component, ships the CLI and Python module alone.
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} COMPONENT Development)

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/libgnssppConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/libgnssppConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libgnsspp
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/libgnssppConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(
    EXPORT libgnssppTargets
    FILE libgnssppTargets.cmake
    NAMESPACE libgnsspp::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libgnsspp
    COMPONENT Development
)
install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/libgnssppConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/libgnssppConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/libgnsspp
    COMPONENT Development
)

configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/libgnsspp.pc.in
    ${CMAKE_CURRENT_BINARY_DIR}/libgnsspp.pc
    @ONLY
)
install(
    FILES ${CMAKE_CURRENT_BINARY_DIR}/libgnsspp.pc
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
    COMPONENT Development
)

if(DOXYGEN_FOUND)
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/Doxyfile.in
        ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile
        @ONLY
    )
    add_custom_target(
        doc_doxygen
        COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
        COMMENT "Generating API documentation with Doxygen"
        VERBATIM
    )
endif()

set(CPACK_PACKAGE_NAME "libgnsspp")
set(CPACK_PACKAGE_VENDOR "libgnss++")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "GNSS processing library and CLI toolchain")
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_RESOURCE_FILE_LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE)
if(WIN32)
    set(CPACK_GENERATOR "ZIP")
else()
    set(CPACK_GENERATOR "TGZ;DEB")
endif()
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "libgnss++ maintainers")
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
# The installed command surface includes Python-based diagnostics and demo
# tooling, while the exported static CMake targets expose Eigen headers to
# downstream consumers. Keep those runtime/development requirements explicit
# in the Debian package metadata; shlibdeps adds the platform C/C++ runtime
# dependencies discovered from the installed ELF executables.
set(CPACK_DEBIAN_PACKAGE_DEPENDS
    "libeigen3-dev, python3, python3-numpy, python3-matplotlib")
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
include(CPack)

# Visibility library (fisheye camera, satellite LOS/NLOS)
if(OpenCV_FOUND)
    add_library(gnss_visibility_lib STATIC
        src/visibility/fisheye_camera.cpp
        src/visibility/proj_fisheye.cpp
        src/visibility/im2fisheye.cpp
        src/visibility/mask_fisheye.cpp
        src/visibility/kml_tour.cpp
        src/visibility/satellite_visibility.cpp
    )
    target_include_directories(gnss_visibility_lib PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    target_link_libraries(gnss_visibility_lib PUBLIC ${OpenCV_LIBS})
else()
    message(STATUS "OpenCV not found; skipping visibility library")
endif()

# KML library (Google Earth KML/KMZ generation)
add_library(gnss_kml_lib STATIC
    src/kml/types.cpp src/kml/utils.cpp src/kml/elements.cpp
    src/kml/animation.cpp src/kml/camera.cpp src/kml/tour.cpp src/kml/writer.cpp
)
target_include_directories(gnss_kml_lib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

if(EMSCRIPTEN)
    # The browser build only packages selected batch CLI tools as WebAssembly
    # modules for the web/ GUI; examples, Python, ROS 2 and tests stay native.
    add_subdirectory(wasm)
    return()
endif()

# Add subdirectories
option(GNSSPP_BUILD_EXAMPLES "Build the examples/ programs" ON)
if(GNSSPP_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
add_subdirectory(apps)
if(GNSSPP_BUILD_PYTHON_BINDINGS)
    add_subdirectory(python)
endif()
if(ament_cmake_FOUND AND rclcpp_FOUND AND sensor_msgs_FOUND AND geometry_msgs_FOUND AND nav_msgs_FOUND AND std_msgs_FOUND)
    set(GNSSPP_HAS_ROS2 ON)
    add_subdirectory(ros2)
else()
    set(GNSSPP_HAS_ROS2 OFF)
    message(STATUS "ROS2 dependencies not found; skipping ros2/ node build")
endif()
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
