if(TARGET igl::core)
    return()
endif()

message(STATUS "Third-party: creating target 'igl::core'")

# libigl main (b2f437c6) plus the two fixes that let this build use it unpatched:
#   - libigl#2614: igl::parallel_for keeps a pool of threads since 2.6.4, and a process forked
#     after its first use hung in the next parallel loop. Python's multiprocessing forks by
#     default on Linux before 3.14: qslim hung in such a worker.
#   - libigl#2615: libigl includes Shewchuk's predicates as <libigl_predicates.h>. As
#     <predicates.h> it could find hypre's header of that name, which WMTK_WITH_POLYFEM has on
#     the include path (recipes/polysolve.cmake turns hypre on there).
# polyfem pins its own libigl, but its include(libigl) finds this recipe, so a build with both
# has one libigl, this one.
include(FetchContent)
CPMAddPackage(
    libigl
    GIT_REPOSITORY https://github.com/libigl/libigl.git
    GIT_TAG 14a0b6a87c4ae82c2ea0f3a9919e67d20a231f09
    OPTIONS
        # ipc-toolkit (and polyfem) link igl::predicates. This line read `LIBIGL_PREDICATES OFF`,
        # unquoted, which CPM takes as two options, LIBIGL_PREDICATES and OFF, each set ON: the
        # predicates were on all along. The toolkit's own exact predicates are
        # Indirect_Predicates (src/wmtk/utils/predicates.cpp).
        "LIBIGL_PREDICATES ON"
        # LIBIGL_COPYLEFT_TETGEN ON
)

# include(eigen)
FetchContent_MakeAvailable(libigl)
