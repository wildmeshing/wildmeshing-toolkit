# tight (https://gitlab.com/minimize-solve/tight), the interval arithmetic of polyfem's Jacobian
# check (polyfem -> hocgv-miso -> misolib -> tight); only a WMTK_WITH_POLYFEM build includes it.
# License: GPL-3.0
#
# This recipe exists for the two choices below, TIGHT_SIMD and NFG_GIT_TAG. The commit is the one
# misolib pins, 9f1006b1.
#
# misolib loads tight with include(tight) after appending its own recipe directory to
# CMAKE_MODULE_PATH, so this recipe, earlier on the path, is the one found (as polyfem's
# include()s find wmtk's recipes, recipes/polyfem.cmake).

if(TARGET tight::tight)
    return()
endif()

message(STATUS "Third-party: creating target 'tight::tight'")

# tight compiles itself, and through its nfg target what links it (hocgv-miso), for the CPU of the
# machine that runs cmake: TIGHT_SIMD defaults to AUTO, which on an x86 machine with AVX2 adds
# -mavx2 -mfma (83 files on Kirby). This repo builds its dependencies for the compiler's default
# instruction set (cmake/FindAVX.cmake), so TIGHT_SIMD is the baseline instead: SSE2 on x86-64
# (tight adds -msse2, which x86-64 already has), ARMNEON on arm64 (what AUTO picks there: tight
# adds -march=armv8-a+simd and simde, whose headers NFG's numerics.h includes under __ARM_NEON).
# A cache entry, not a CPM option: tight declares it with set(CACHE) under CMP0126's OLD
# behaviour, which drops a normal variable of the same name.
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _wmtk_tight_proc)
if(_wmtk_tight_proc MATCHES "^(aarch64|arm)")
    set(_wmtk_tight_simd ARMNEON)
elseif(_wmtk_tight_proc MATCHES "^(x86_64|amd64)")
    set(_wmtk_tight_simd SSE2)
else()
    set(_wmtk_tight_simd NONE)
endif()
set(TIGHT_SIMD ${_wmtk_tight_simd} CACHE STRING
    "SIMD instruction set for tight (AUTO, AVX2, SSE2, ARMNEON, NONE)")

# The build has one NFG. tight fetches its own, which it lets us choose: the commit VolumeRemesher
# and fast-envelope pin (recipes/volumeremesher.cmake). With equal pins it does not matter whose
# declaration wins (it has varied with the CMake version and with what the CPM cache already
# holds). Keep it equal to theirs.
set(NFG_GIT_TAG "5ea6b9f525769c0a2a39009ff6f399129ec14a38" CACHE STRING "NFG commit tight builds against")

include(CPM)
CPMAddPackage(
    NAME tight
    GITLAB_REPOSITORY minimize-solve/tight
    GIT_TAG 9f1006b1d6d3b84c0b309928e520dfba2e3f803c
)
