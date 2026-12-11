# EMBER 再現実装（A0: 初期算術）。SPEC 版0.5 の許可範囲はビルドと GMP 差分試験の実行。
# CODE_REVIEW CR-5: C++17 は使用要件として利用側へ伝播し、GMP・試験の生成はオプションで分離する。
# NEXT_PLANS_REVIEW §6.3: スモーク検査は GMP/POSIX 非依存で、MSVC でも構成できる。
cmake_minimum_required(VERSION 3.16)
project(ember LANGUAGES CXX)

add_library(ember_core INTERFACE)
target_include_directories(ember_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(ember_core INTERFACE cxx_std_17)

option(EMBER_BUILD_TESTS "A0 の試験をビルドする（スモークは常時、GMP 差分試験は非 MSVC のみ）" ON)
# ベンチは計測専用。算術コアには計装を入れない（docs/BENCH_SPEC.md §7）。既定 OFF。
option(EMBER_BUILD_BENCH "A0 ベンチをビルドする（Linux + msr PMU + CAP_PERFMON が要る）" OFF)
# ツール（CLI）。★ Linux 先行（一般サイズ・セル木自動切替対応）。既定 OFF。
option(EMBER_BUILD_TOOL "ember-bool（CLI）と単体・端から端までの試験をビルドする" OFF)
# Stage 2 Optional CUDA GPU Backend（既定 OFF。CPU コア src/ember/*.hpp は一切変更しない）
option(EMBER_ENABLE_CUDA "Optional CUDA GPU backend (requires nvcc, compiled with --fmad=false)" OFF)
# Persistent C/C++ Shared Library API (for Python ctypes/NumPy & FFI)
option(EMBER_BUILD_API "Build shared C/C++ library libember_api for Python/FFI" OFF)

if(EMBER_ENABLE_CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
      set(CMAKE_CUDA_ARCHITECTURES "native")
    else()
      set(CMAKE_CUDA_ARCHITECTURES "75;80;86;89")
    endif()
  endif()
  enable_language(CUDA)
  add_library(ember_cuda STATIC
    src/ember_cuda/cuda_build_planes.cu
    src/ember_cuda/cuda_leaf_engine.cu
  )
  target_include_directories(ember_cuda PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(ember_cuda PUBLIC ember_core)
  set_target_properties(ember_cuda PROPERTIES
    CUDA_STANDARD 17
    CUDA_STANDARD_REQUIRED ON
    CUDA_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
  )
  # ★ --fmad=false is MANDATORY so GPU IEEE-754 binary64 FP filters match CPU -ffp-contract=off
  target_compile_options(ember_cuda PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>
    $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CXX_COMPILER_ID:GNU,Clang>>:-Xcompiler=-Wall,-Wextra,-ffp-contract=off>
  )
endif()

if(EMBER_BUILD_TESTS)
  enable_testing()

  # --- スモーク検査: GMP/POSIX 非依存。MSVC を含むすべての対象でビルド・実行できる -------
  # ★ このスモークの成功を GMP 差分試験全体の成功に読み替えないこと。
  add_executable(ember_a0_smoke tests/msvc_smoke.cpp)
  target_link_libraries(ember_a0_smoke PRIVATE ember_core)
  # ★ -ffp-contract=off は採用済みの「縮約禁止」を実装する指定（SPEC 版0.12 の浮動小数点の契約）。
  #   この機械の g++ 15.2.0 は -Q --help=common で既定 -ffp-contract=fast（実測）。
  #   Clang の既定 on は処理系の文書に基づく伝聞。いずれにせよ【付けなければ縮約され得る】。
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ember_a0_smoke PRIVATE -Wall -Wextra -ffp-contract=off)
  elseif(MSVC)
    target_compile_options(ember_a0_smoke PRIVATE /W4 /permissive-)
  endif()
  add_test(NAME a0_smoke COMMAND ember_a0_smoke)

  # --- GMP 差分試験と compile-fail 試験: POSIX + GMP + bash が要る -----------------------
  if(MSVC)
    message(NOTICE "ember: A0 の GMP 差分試験・compile-fail 試験は MSVC 未対応"
                   "（POSIX 子プロセス検査・bash ドライバー・GMP を含む）。"
                   " スモーク検査のみ構成した。差分試験は未実行として記録すること。")
  else()
    # GMP は検証専用（本番の算術経路に混入させない。SPEC §4）
    find_library(GMP_LIB gmp REQUIRED)

    add_executable(ember_a0_tests tests/test_main.cpp)
    target_link_libraries(ember_a0_tests PRIVATE ember_core ${GMP_LIB})
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(ember_a0_tests PRIVATE -Wall -Wextra -ffp-contract=off)
    endif()
    add_test(NAME a0_gmp_differential COMMAND ember_a0_tests)

    find_program(BASH_PROGRAM bash)
    if(BASH_PROGRAM AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      add_test(NAME a0_compile_fail
               COMMAND ${BASH_PROGRAM} ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_compile_fail.sh
                       ${CMAKE_CXX_COMPILER} ${CMAKE_CURRENT_SOURCE_DIR})
    else()
      message(NOTICE "ember: compile-fail 試験は bash + GCC/Clang 前提のため登録しない（未実行として記録）。")
    endif()
  endif()
endif()

if(EMBER_BUILD_TOOL)
  enable_testing()
  if(MSVC)
    message(NOTICE "ember: ツールは Linux 先行（POSIX の rename/fsync/lstat を使う）。"
                   " MSVC では構成しない。未検証を対応済みとしないこと。")
  else()
    # ★ ツール層のみスレッドを使う（ember_core は無スレッド契約を維持）
    find_package(Threads REQUIRED)
    # ★ CLI の本体。★ コアと同じ FP のビルド条件を必ず付ける（TOOL_DESIGN_PLAN 版8 §6.1）。
    add_executable(ember_bool tools/ember_bool_main.cpp)
    target_include_directories(ember_bool PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(ember_bool PRIVATE ember_core Threads::Threads)
    if(EMBER_ENABLE_CUDA)
      target_link_libraries(ember_bool PRIVATE ember_cuda)
      target_compile_definitions(ember_bool PRIVATE EMBER_ENABLE_CUDA=1)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(ember_bool PRIVATE -Wall -Wextra -ffp-contract=off)
    endif()

    # ★ 単体試験。名簿はこのソースが持ち、自分で照合して 0 なら自分を失敗させる。
    #   ★ 独立判定器（tests/tool_judge.hpp）が GMP を使う。GMP は検証専用で、製品には入れない。
    find_library(GMP_LIB gmp REQUIRED)
    add_executable(ember_tool_tests tests/test_tool.cpp)
    target_include_directories(ember_tool_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
                                                        ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_link_libraries(ember_tool_tests PRIVATE ember_core Threads::Threads ${GMP_LIB})
    # ★ 故障注入の継ぎ目は【試験だけ】に入れる（製品の CLI には入れない）。
    target_compile_definitions(ember_tool_tests PRIVATE EMBER_TOOL_TEST_FAULTS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(ember_tool_tests PRIVATE -Wall -Wextra -ffp-contract=off)
    endif()
    add_test(NAME tool_unit COMMAND ember_tool_tests)

    # ★ 端から端まで。実行ファイルを起動するので bash が要る（a0_compile_fail と同型）。
    find_program(BASH_PROGRAM bash)
    if(BASH_PROGRAM)
      add_test(NAME tool_end_to_end
               COMMAND ${BASH_PROGRAM} ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_tool_cli.sh
                       $<TARGET_FILE:ember_bool>
                       ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/tool)
    else()
      message(NOTICE "ember: tool_end_to_end は bash 前提のため登録しない（未実行として記録）。")
    endif()

    if(EMBER_ENABLE_CUDA)
      add_executable(ember_cuda_tests tests/test_cuda.cpp)
      target_include_directories(ember_cuda_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
                                                          ${CMAKE_CURRENT_SOURCE_DIR}/tests)
      target_link_libraries(ember_cuda_tests PRIVATE ember_core ember_cuda Threads::Threads ${GMP_LIB})
      target_compile_definitions(ember_cuda_tests PRIVATE EMBER_ENABLE_CUDA=1)
      if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(ember_cuda_tests PRIVATE -Wall -Wextra -ffp-contract=off)
      endif()
      add_test(NAME cuda_unit COMMAND ember_cuda_tests)
    endif()
  endif()
endif()

if(EMBER_BUILD_API)
  find_package(Threads REQUIRED)
  add_library(ember_api SHARED src/ember_api/ember_c_api.cpp)
  target_include_directories(ember_api
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(ember_api PRIVATE ember_core Threads::Threads)
  target_compile_definitions(ember_api
    PUBLIC EMBER_API_SHARED=1
    PRIVATE EMBER_API_EXPORTS=1
  )
  if(EMBER_ENABLE_CUDA)
    target_link_libraries(ember_api PRIVATE ember_cuda)
    target_compile_definitions(ember_api PRIVATE EMBER_ENABLE_CUDA=1)
  endif()
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ember_api PRIVATE -Wall -Wextra -ffp-contract=off)
  elseif(MSVC)
    target_compile_definitions(ember_api PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
    target_compile_options(ember_api PRIVATE /W4 /permissive- /fp:precise /wd4127 /wd4324)
  endif()

  if(EMBER_BUILD_TESTS)
    enable_testing()
    add_executable(ember_api_tests tests/test_api.cpp)
    target_include_directories(ember_api_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(ember_api_tests PRIVATE ember_api)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(ember_api_tests PRIVATE -Wall -Wextra -ffp-contract=off)
    elseif(MSVC)
      target_compile_definitions(ember_api_tests PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
      target_compile_options(ember_api_tests PRIVATE /W4 /permissive- /fp:precise /wd4324)
    endif()
    add_test(NAME api_unit COMMAND ember_api_tests)
  endif()
endif()

if(EMBER_BUILD_BENCH)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(ember_a0_bench bench/a0_bench.cpp)
    target_include_directories(ember_a0_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/bench)
    target_link_libraries(ember_a0_bench PRIVATE ember_core)

    # 生成コード確認の記録を、この【ソースと構成】に紐づけるための指紋
    # （BENCH_SPEC §5.5。バイナリのハッシュそのものではない）。
    set(_ember_fp_input "")
    set(_ember_fp_files bench/a0_bench.cpp bench/harness.hpp
                        src/ember/bounded_int.hpp src/ember/fallible.hpp src/ember/geometry.hpp)
    foreach(_f ${_ember_fp_files})
      file(SHA256 ${CMAKE_CURRENT_SOURCE_DIR}/${_f} _h)
      string(APPEND _ember_fp_input "${_h}")
      # ★ 指紋の陳腐化を防ぐ（BENCH_REVIEW §10）: これらが変わったら再構成させる。
      #    構成時に作った指紋が、再ビルド後のソースと食い違わないようにする。
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
                   ${CMAKE_CURRENT_SOURCE_DIR}/${_f})
    endforeach()
    # 実際に効くコンパイルフラグ（-O2 / -O3 の違いを識別するため）も入力に含める。
    string(TOUPPER "${CMAKE_BUILD_TYPE}" _ember_cfg_upper)
    string(APPEND _ember_fp_input
           "|${CMAKE_CXX_COMPILER_ID}|${CMAKE_CXX_COMPILER_VERSION}|${CMAKE_BUILD_TYPE}"
           "|${CMAKE_CXX_FLAGS}|${CMAKE_CXX_FLAGS_${_ember_cfg_upper}}")
    string(SHA256 _ember_fp "${_ember_fp_input}")
    string(SUBSTRING "${_ember_fp}" 0 16 _ember_fp_short)
    target_compile_definitions(ember_a0_bench
                               PRIVATE EMBER_BENCH_FINGERPRINT="${_ember_fp_short}")
    message(NOTICE "ember: ベンチの指紋 = ${_ember_fp_short}"
                   "（補助識別子。生成コード確認の記録にこの文字列と、"
                   "実バイナリの SHA-256・ビルド条件を併記すること）")
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(ember_a0_bench PRIVATE -Wall -Wextra)
    endif()
    # ★ 試験として登録しない。測定は明示的に手動で実行する。
    # ★ 実行には CAP_PERFMON が要り、実行ファイルは実 Linux fs に置く必要がある
    #    （virtiofs のバインドマウント上では file capability が効かない）。
    message(NOTICE "ember: ベンチを構成した。実行前に CAP_PERFMON の付与と"
                   " 実 Linux fs への配置が要る。測定は手動で実行すること。")
  else()
    message(NOTICE "ember: ベンチは Linux 専用（perf_event_open）。この対象では構成しない。")
  endif()
endif()
