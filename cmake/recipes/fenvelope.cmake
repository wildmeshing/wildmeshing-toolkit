# Fast envelope
# License: MIT

if(TARGET FastEnvelope::FastEnvelope)
    return()
endif()

message(STATUS "Third-party: creating target 'FastEnvelope::FastEnvelope'")

include(CPM)
CPMAddPackage(
    NAME FastEnvelope
    # wildmeshing fork, forked from daniel-zint/fast-envelope @ 0a7a6c8.
    # Carries PR #1 (perf: hoist per-node box-cut work) and PR #2, which drops the
    # vendored expansion arithmetic for MarcoAttene's NFG + Indirect_Predicates -- the
    # same pair VolumeRemesher uses. Two copies of those cannot share a binary: both put
    # `expansionObject` in the global namespace and disagree on whether its members are
    # static, which the Itanium ABI mangles identically, so calls through the wrong
    # convention have their arguments shifted by a register.
    #
    # Plus PR #3, which is required with #2: `genericPoint::orient3D` returns the opposite
    # sign from the predicates #2 replaced, and FastEnvelope reads those predicates as the
    # height of the implicit point over an oriented plane -- a point is in a prism when it
    # is below every outward face, i.e. every face NEGATIVE. Forwarding the raw sign makes
    # containment fail everywhere, so the envelope silently grows far more conservative
    # than the requested epsilon rather than erroring out.
    #
    # PR #3 also puts back the graded cascade that #2 removed along with the arithmetic it
    # fronted: the vendored semi-static double filter, then Indirect_Predicates' interval
    # stage, then its exact one. Indirect_Predicates has no double-precision tier of its
    # own, so without the first every query went straight to interval arithmetic, which on
    # arm64 switches the FPU rounding mode twice per predicate -- 48% of samples in
    # `fesetround` and 2.5-3.4x the runtime here. The filter is self-contained double code
    # and reintroduces none of the duplicate expansion definitions that #2 existed to
    # remove.
    #
    # Then PR #5, which drops geogram, libigl and TBB entirely (the three predicate backends
    # collapse to one over Indirect_Predicates, so `FAST_ENVELOPE_WITH_GEOGRAM_PREDICATES`,
    # `..._PSM_PREDICATES` and `FAST_ENVELOPE_ENABLE_TBB` no longer exist and neither does the
    # igl::predicates link this file used to add), moves the sources under src/fastenvelope/
    # leaving <fastenvelope/FastEnvelope.h> resolving as before, and switches the tests to
    # Catch2. And PR #6, which adds envelopes built from edges rather than triangles -- both
    # `FastEnvelope::init(V, edges, eps)` in 3D and the new `FastEnvelope2D` -- which is what
    # lets Envelope answer segment and 2D queries exactly instead of throwing.
    #
    # And PR #8, which points fast-envelope's own Indirect_Predicates declaration
    # (cmake/recipes/ipred.cmake) at the same commit VolumeRemesher uses. FetchContent keeps
    # the first declaration and silently ignores later ones, so while the two disagreed the
    # include order here decided the version for both -- volumeremesher comes first in the
    # top-level CMakeLists, so fast-envelope ran on a different Indirect_Predicates than the
    # one it was built and tested against upstream. Now that both pin the same commit that
    # include order no longer matters; keep them moving together.
    #
    # And PR #9, which follows VolumeRemesher 75a70dc onto NFG ecd60a8 and MarcoAttene's
    # Indirect_Predicates a5cb2c4. Both now define everything inside namespaces (NFG, IPs),
    # and fast-envelope did not compile against them -- which it gets here regardless of its
    # own pin, because VolumeRemesher's declaration comes first.
    #
    # And PR #10, which follows VolumeRemesher #28 onto NFG 9b7635a (MarcoAttene/NFG#4: MSVC
    # x64 counts as SSE2, see volumeremesher.cmake). VolumeRemesher, fast-envelope and this
    # repository now all name the same upstream NFG and Indirect_Predicates commits.
    #
    # And PR #11, which follows VolumeRemesher #30 onto wildmeshing/NFG#1 (05f99ea: 9b7635a
    # plus bignatural::trimMemoryPool(), see volumeremesher.cmake). Identical NFG pins again.
    #
    # And PR #12, which follows VolumeRemesher #35 back onto upstream: MarcoAttene/NFG aeec975,
    # where the fork's changes are merged. Identical NFG and Indirect_Predicates pins again,
    # neither of them a fork.
    #
    # And PR #13, the cost of one query: per-query facet records for the double filters, one TPI
    # prefilter per point, a one-corner AABB triangle-box test, direct orient predicates, no heap
    # allocation per candidate prism. Every answer unchanged (5.62M recorded queries replayed).
    #
    # And PR #14, which keeps NFG's implicit_point.h out of the public headers: through
    # FastEnvelope.h it turned on `#pragma STDC FENV_ACCESS ON` in every file here that includes
    # the envelope, which made the compiler use constrained floating-point operations there and
    # lose some vectorization. Every answer unchanged.
    #
    # And PR #15, which tests each point a query finds only against the boxes around it: a 2D
    # segment query against the rectangles whose bounds meet the point's (found in the tree
    # beyond 32 candidates), a 3D triangle query's TPI points against the cover prisms near
    # them. Both tested every candidate, which made a query quadratic in the boxes it cuts --
    # one segment along 4000 collinear input edges took 7 s, and triwild's input simplification
    # ran for hours on a curve network drawn many times over. Every answer unchanged.
    #
    # And PR #16, which finds those 2D boxes in an index of the query's own candidates rather
    # than in the envelope-wide tree. The tree returned every box around a point, the ones the
    # query had already reached included -- hundreds of them on a curve drawn hundreds of times
    # over, which made it twice as slow there as the scan. A box now leaves the index once
    # reached. Every answer unchanged.
    #
    # And PR #17, which merges a 2D envelope's axis-aligned segments that lie on one line, with
    # one eps, and whose rectangles overlap or touch, into the one rectangle around them -- the
    # same region bit for bit, since every corner of an exactly axis-aligned rectangle is one
    # rounding of a coordinate plus or minus the tolerance. A curve drawn hundreds of times over
    # left hundreds of rectangles on every point of it. Every answer unchanged.
    #
    # And PR #18, which inlines `to_2d` -- out of line, the AABB triangle search paid a call and
    # two integer divisions for both corners of every box it tested, 15% of an exact
    # simplification of a dense surface -- and skips the prisms whose box misses an LPI point,
    # bounded from the indirect predicates' interval lambdas, before testing the point exactly.
    # Every answer unchanged.
    #
    # And PR #19, which follows VolumeRemesher #46 onto NFG 5ea6b9f. Identical NFG pins again.
    GITHUB_REPOSITORY wildmeshing/fast-envelope
    # main. A commit rather than a branch name, so the build stays reproducible.
    GIT_TAG 8b9512625805325d257a66168e99782bfab86eea
    OPTIONS
    "FAST_ENVELOPE_WITH_UNIT_TESTS OFF"
)

# The FastEnvelope::FastEnvelope alias, and the cli11/libigl this file used to include for it,
# are gone: since #5 fast-envelope declares the alias itself and needs neither library.
set_target_properties(FastEnvelope PROPERTIES FOLDER third_party)