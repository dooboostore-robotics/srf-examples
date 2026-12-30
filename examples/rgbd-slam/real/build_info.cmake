# 빌드할 때마다: 커밋과 미커밋 파일 수 (저장소와 libs/ 하나씩) → OUT 의 build_info.cpp. 글이 그대로면 안 고친다 (다시 컴파일하지 않게)
execute_process(COMMAND sh -c "line() { echo \"$1 $(git -C \"$2\" rev-parse --short=12 HEAD) uncommitted=$(git -C \"$2\" status --porcelain --ignore-submodules=all | wc -l)\"; }; line srf-examples .; for d in libs/*/; do line \"$d\" \"$d\"; done"
  WORKING_DIRECTORY "${ROOT}" OUTPUT_VARIABLE BUILD_INFO ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE)
file(CONFIGURE OUTPUT "${OUT}" CONTENT "#include \"build_info.hpp\"\nnamespace rgbd_slam { const char* const BUILD_INFO = R\"(@BUILD_INFO@)\"; }\n" @ONLY)
