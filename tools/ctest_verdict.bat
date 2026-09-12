@echo off
rem ============================================================================
rem CTest 実行結果の判定器（PMU_MSVC_REVIEW §8.2 の残件 A）
rem
rem 使い方: tools\ctest_verdict.bat <ctest の出力ログ> <期待する試験名>
rem
rem 「成功」と判定するのは、次をすべて満たす場合だけ:
rem   (1) CTest の要約が「100%% tests passed, 0 tests failed out of 1」であること
rem       （＝ 実行件数がちょうど 1 件で、すべて成功）
rem   (2) その 1 件が期待する試験名であること
rem   (3) その行が Passed であること
rem 判定器そのものは tools\msvc_selfcheck.bat が固定入力で検査する。
rem
rem 終了コード: 0=成功と判定 / 1=不成功と判定 / 90=引数やファイルの問題
rem ============================================================================
setlocal EnableDelayedExpansion

set LOGFILE=%~1
set TESTNAME=%~2
if "%LOGFILE%"=="" (echo [判定器] ログファイルを指定してください & exit /b 90)
if "%TESTNAME%"=="" (echo [判定器] 期待する試験名を指定してください & exit /b 90)
if not exist "%LOGFILE%" (echo [判定器] ログが見つかりません: %LOGFILE% & exit /b 90)

rem (1) 実行件数がちょうど 1 件で全件成功
findstr /C:"100%% tests passed, 0 tests failed out of 1" "%LOGFILE%" > nul
if errorlevel 1 (
  echo [判定器] 不成功: 「100%% tests passed, 0 tests failed out of 1」が無い
  exit /b 1
)

rem (2)(3) その 1 件が期待する試験名で、Passed であること
findstr /C:"%TESTNAME%" "%LOGFILE%" | findstr /C:"Passed" > nul
if errorlevel 1 (
  echo [判定器] 不成功: 「%TESTNAME%」が Passed として現れない
  exit /b 1
)

echo [判定器] 成功: %TESTNAME% が 1 件だけ実行され、成功している
exit /b 0
