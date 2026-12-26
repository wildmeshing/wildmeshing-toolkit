# PolyFEM (https://github.com/polyfem/polyfem)
# License: MIT
#
# polyfem's sources only (polyfem_SOURCE_DIR, polyfem_BINARY_DIR); recipes/polyfem.cmake builds them.

include(CPM)
# uday/imagesim: polyfem main (2b302cb749) and the image-simulation work.
CPMAddPackage(
    NAME polyfem
    GITHUB_REPOSITORY polyfem/polyfem
    GIT_TAG 2896b4a384a6fde0fac5183c9bae4dcd8e22e8a6
    DOWNLOAD_ONLY YES
)
