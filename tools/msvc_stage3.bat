@echo off
rem ============================================================================
rem MSVC 段階 3: 実 MSVC でのコア + スモーク検査
rem （NEXT_PLANS §II-7、PMU_MSVC_REVIEW §7 の V2-4 に対応）
rem
rem ★ 前提: MSVC Build Tools の「開発者コマンドプロンプト」から実行すること
rem    （Visual Studio IDE は不要）。
rem ★ 本スクリプトは各コマンドの失敗で中断し、完了表示の前に次を【検査】する:
rem      (1) PATH の cl.exe が Microsoft のコンパイラであること
rem      (2) CMake が実際に MSVC を選んだこと（CMakeCXXCompiler.cmake の COMPILER_ID）
rem      (3) Debug と Release が【別々の構成】としてビルドされたこと（別々の実行ファイル）
rem      (4) スモークが【実際に実行され】、期待する成功印を出したこと（構成ごとに 1 件）
rem
rem 使い方:  tools\msvc_stage3.bat  [出力ディレクトリー]   既定: build\msvc-stage3
rem 終了コード: 0=成功 / 1=cl 不在・非 MSVC / 2=構成失敗 / 3=ビルド失敗
rem              4=試験失敗 / 5=検査不合格（MSVC 不採用・構成不足・スモーク未実行）/ 90=出力先
rem ============================================================================
setlocal EnableDelayedExpansion

set OUTDIR=%~1
if "%OUTDIR%"=="" set OUTDIR=build\msvc-stage3
set BUILDDIR=%OUTDIR%\build
set LOG=%OUTDIR%\stage3.log

if exist "%OUTDIR%" (
  echo [中断] 出力先が既に存在します: %OUTDIR%
  echo        既存の内容を削除しません。空の新しいパスを指定してください。
  exit /b 90
)
mkdir "%OUTDIR%" || (echo [中断] 出力先を作成できません & exit /b 90)
echo == MSVC 段階 3 %DATE% %TIME% > "%LOG%"
echo == 出力先: %OUTDIR% >> "%LOG%"

rem --- (0) 判定器の自己診断（§8.2・§8.3）。失敗したら実作業を始めない ---------
echo ---- 判定器の自己診断 ---- >> "%LOG%"
call "%~dp0msvc_selfcheck.bat" >> "%LOG%" 2>&1
if errorlevel 1 (
  echo [中断] 判定器の自己診断に失敗しました。実作業を開始しません。
  type "%LOG%"
  exit /b 5
)
echo    (0) 判定器の自己診断: OK

rem --- (1) 実 MSVC の確認 -----------------------------------------------------
where cl.exe >> "%LOG%" 2>&1
if errorlevel 1 (
  echo [中断] cl.exe が PATH にありません。開発者コマンドプロンプトで実行してください。
  echo [中断] cl.exe が見つからない >> "%LOG%"
  exit /b 1
)
echo ---- cl バナー ---- >> "%LOG%"
cl.exe 2>> "%LOG%"
cl.exe 2>&1 | findstr /C:"Microsoft" > nul
if errorlevel 1 (
  echo [中断] cl.exe が Microsoft のコンパイラであることを確認できません（clang-cl の可能性）。
  echo [中断] cl のバナーに Microsoft が無い >> "%LOG%"
  exit /b 1
)
echo    (1) PATH の cl.exe は Microsoft のコンパイラ: OK

rem --- 構成 -------------------------------------------------------------------
echo ---- cmake configure ---- >> "%LOG%"
cmake -S . -B "%BUILDDIR%" -DEMBER_BUILD_TESTS=ON >> "%LOG%" 2>&1
if errorlevel 1 (echo [中断] cmake の構成に失敗 & echo [中断] configure 失敗 >> "%LOG%" & exit /b 2)

rem --- (2) CMake が実 MSVC を選んだかの検査（V2-4）-----------------------------
set COMPILER_ID_FILE=
for /r "%BUILDDIR%\CMakeFiles" %%F in (CMakeCXXCompiler.cmake) do set COMPILER_ID_FILE=%%F
if "!COMPILER_ID_FILE!"=="" (
  echo [中断] CMakeCXXCompiler.cmake が見つからず、コンパイラ ID を検査できません。
  echo [中断] CMakeCXXCompiler.cmake 不在 >> "%LOG%"
  exit /b 5
)
echo ---- CMake が選んだコンパイラ ---- >> "%LOG%"
findstr /C:"CMAKE_CXX_COMPILER_ID" "!COMPILER_ID_FILE!" >> "%LOG%" 2>&1
findstr /C:"CMAKE_CXX_COMPILER " "!COMPILER_ID_FILE!" >> "%LOG%" 2>&1
findstr /C:"set(CMAKE_CXX_COMPILER_ID \"MSVC\")" "!COMPILER_ID_FILE!" > nul
if errorlevel 1 (
  echo [中断] CMake が選んだコンパイラが MSVC ではありません。ログの CMAKE_CXX_COMPILER_ID を確認してください。
  echo [中断] COMPILER_ID が MSVC でない >> "%LOG%"
  exit /b 5
)
echo    (2) CMake が選んだコンパイラは MSVC: OK

rem --- ビルドと試験（Debug / Release） ----------------------------------------
for %%C in (Debug Release) do (
  echo ---- build %%C ---- >> "%LOG%"
  rem --verbose でコンパイル命令行をログに残す（構成の設定を主証拠にするため）
  cmake --build "%BUILDDIR%" --config %%C --verbose >> "%LOG%" 2>&1
  if errorlevel 1 (echo [中断] %%C のビルドに失敗 & echo [中断] build %%C 失敗 >> "%LOG%" & exit /b 3)

  rem (3) その構成の実行ファイルが存在するか（Debug と Release が別物であることの根拠）
  if not exist "%BUILDDIR%\%%C\ember_a0_smoke.exe" (
    echo [中断] %%C の実行ファイルが見つかりません: %BUILDDIR%\%%C\ember_a0_smoke.exe
    echo [中断] %%C の実行ファイル不在 >> "%LOG%"
    exit /b 5
  )

  echo ---- ctest %%C ---- >> "%LOG%"
  ctest --test-dir "%BUILDDIR%" -C %%C --output-on-failure > "%OUTDIR%\ctest-%%C.log" 2>&1
  if errorlevel 1 (
    type "%OUTDIR%\ctest-%%C.log" >> "%LOG%"
    echo [中断] %%C の試験に失敗 & echo [中断] ctest %%C 失敗 >> "%LOG%" & exit /b 4
  )
  type "%OUTDIR%\ctest-%%C.log" >> "%LOG%"

  rem (4) スモークが【実際に実行され】成功印を出したか。
  rem     判定は tools\ctest_verdict.bat（自己診断済み）に委ねる。
  call "%~dp0ctest_verdict.bat" "%OUTDIR%\ctest-%%C.log" a0_smoke >> "%LOG%" 2>&1
  if errorlevel 1 (
    echo [中断] %%C: CTest の結果が「a0_smoke が 1 件だけ成功」になっていません。
    echo [中断] %%C: ctest_verdict が不成功 >> "%LOG%"
    exit /b 5
  )
  "%BUILDDIR%\%%C\ember_a0_smoke.exe" > "%OUTDIR%\smoke-%%C.log" 2>&1
  if errorlevel 1 (
    type "%OUTDIR%\smoke-%%C.log" >> "%LOG%"
    echo [中断] %%C のスモークが失敗 & echo [中断] smoke %%C 失敗 >> "%LOG%" & exit /b 4
  )
  type "%OUTDIR%\smoke-%%C.log" >> "%LOG%"
  findstr /C:"msvc_smoke: OK" "%OUTDIR%\smoke-%%C.log" > nul
  if errorlevel 1 (
    echo [中断] %%C のスモーク出力に成功印がありません。
    echo [中断] %%C: "msvc_smoke: OK" が無い >> "%LOG%"
    exit /b 5
  )
  echo    %%C: ビルド・試験・スモークの成功印まで確認: OK
)

rem --- (3) Debug と Release が別構成であることの確認 ---------------------------
rem   主証拠 1: CMake が構成ごとに別のフラグを持つこと（CMakeCache の値を記録する）
echo ---- 構成別フラグ（CMakeCache） ---- >> "%LOG%"
findstr /C:"CMAKE_CXX_FLAGS_DEBUG:" "%BUILDDIR%\CMakeCache.txt" >> "%LOG%" 2>&1
findstr /C:"CMAKE_CXX_FLAGS_RELEASE:" "%BUILDDIR%\CMakeCache.txt" >> "%LOG%" 2>&1
rem   主証拠 2: --verbose のビルドログに現れるコンパイル設定
rem             （Debug は /Od などのデバッグ設定、Release は /O2 などの最適化設定）。
rem   補助: fc /b。比較エラーを差異ありと扱わない（§8.3）。
findstr /C:"/Od" "%LOG%" > nul
set DBGFLAG=%errorlevel%
findstr /C:"/O2" "%LOG%" > nul
set RELFLAG=%errorlevel%
echo ---- 構成の設定検査: /Od の有無=%DBGFLAG% /O2 の有無=%RELFLAG%（0 が「あり」） >> "%LOG%"
if not "%DBGFLAG%"=="0" (
  echo [注意] ビルドログに Debug らしい最適化設定（/Od）が見つかりません。
  echo [注意] /Od が見つからない >> "%LOG%"
)
if not "%RELFLAG%"=="0" (
  echo [注意] ビルドログに Release らしい最適化設定（/O2）が見つかりません。
  echo [注意] /O2 が見つからない >> "%LOG%"
)

rem   補助: fc の終了コードを 0=同一 / 1=差異あり / 2 以上=比較エラー として分類する。
rem   比較エラーを「差異あり」と扱わない（§8.3）。
fc /b "%BUILDDIR%\Debug\ember_a0_smoke.exe" "%BUILDDIR%\Release\ember_a0_smoke.exe" > nul 2>&1
set FCRC=%errorlevel%
echo ---- fc /b の終了コード = %FCRC% >> "%LOG%"
if "%FCRC%"=="0" (
  echo [中断] Debug と Release の実行ファイルが同一です（別構成としてビルドされていません）。
  echo [中断] fc=0（同一バイナリ） >> "%LOG%"
  exit /b 5
)
if not "%FCRC%"=="1" (
  echo [中断] fc の比較に失敗しました（終了コード %FCRC%）。差異ありとは判定しません。
  echo [中断] fc の比較エラー >> "%LOG%"
  exit /b 5
)
echo    (3) Debug と Release: 構成設定の確認と、fc=1（差異あり）: OK

echo ---- 完了（全検査に合格） ---- >> "%LOG%"
echo.
echo == 段階 3 完了。ログ: %LOG%
echo    検査済み: 判定器の自己診断 / 実 MSVC / CMake の COMPILER_ID=MSVC / Debug と Release の別構成 /
echo              各構成でスモークが 1 件実行され成功印を出したこと
echo    注記: 構成・実行されたのは a0_smoke のみです。
echo          GMP 差分試験（EA-01〜EA-12）は POSIX/GMP 依存のため MSVC では
echo          【未実行】であり、本結果をその成功に読み替えないでください。
exit /b 0
