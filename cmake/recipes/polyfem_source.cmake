# PolyFEM (https://github.com/polyfem/polyfem)
# License: MIT
#
# polyfem's sources only (polyfem_SOURCE_DIR, polyfem_BINARY_DIR); recipes/polyfem.cmake builds them.

include(CPM)
# polyfem main, with the image-simulation work (polyfem#588).
CPMAddPackage(
    NAME polyfem
    GITHUB_REPOSITORY polyfem/polyfem
    GIT_TAG 66848b17bb5242c32b178404b335121dff037a3c
    DOWNLOAD_ONLY YES
)
