# PolyFEM (https://github.com/polyfem/polyfem)
# License: MIT
#
# polyfem's sources only (polyfem_SOURCE_DIR, polyfem_BINARY_DIR); recipes/polyfem.cmake builds them.

include(CPM)
# uday/imagesim: polyfem main (2b302cb749) and the image-simulation work.
CPMAddPackage(
    NAME polyfem
    GITHUB_REPOSITORY polyfem/polyfem
    GIT_TAG e87f34288f047257b4b76bfb7841b15c735e80ff
    DOWNLOAD_ONLY YES
)
