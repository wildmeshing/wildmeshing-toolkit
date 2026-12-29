# PolyFEM (https://github.com/polyfem/polyfem)
# License: MIT
#
# polyfem's sources only (polyfem_SOURCE_DIR, polyfem_BINARY_DIR); recipes/polyfem.cmake builds them.

include(CPM)
# polyfem main, with the image-simulation work (polyfem#588).
CPMAddPackage(
    NAME polyfem
    GITHUB_REPOSITORY polyfem/polyfem
    GIT_TAG 3ae3c209ef1fb21ee95b1fca99ba691ee1ea7a1e
    DOWNLOAD_ONLY YES
)
