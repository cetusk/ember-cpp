@echo off
rem ============================================================================
rem 判定器の自己診断（PMU_MSVC_REVIEW §8.2・§8.3 の負の対照）
rem
rem tools\ctest_verdict.bat と fc の終了コード解釈を、固定入力で検査する。
rem msvc_stage3.bat は実作業の【前に】これを呼び、失敗したら何もせず中断する
rem （変異試験ドライバーの --self-check と同じ方針）。
rem
rem 終了コード: 0=すべて期待どおり / 1=判定器の不備を検出 / 90=前提の問題
rem ============================================================================
setlocal EnableDelayedExpansion
set ROOT=%~dp0..
set FIX=%ROOT%\tests\fixtures\ctest
set ERRS=0

if not exist "%FIX%\ok-1test.log" (
  echo [自己診断] 固定入力が見つかりません: %FIX%
  exit /b 90
)

rem --- CTest 判定器: 期待する判定と一致するか -------------------------------
call :expect "%FIX%\ok-1test.log"    a0_smoke 0 "1 件成功（正の対照）"
call :expect "%FIX%\zero-tests.log"  a0_smoke 1 "0 件（試験が走っていない）"
call :expect "%FIX%\other-name.log"  a0_smoke 1 "別名の試験が 1 件"
call :expect "%FIX%\failed.log"      a0_smoke 1 "試験が失敗"
call :expect "%FIX%\two-tests.log"   a0_smoke 1 "2 件実行（想定外の構成）"

rem --- fc の終了コード解釈の検査（§8.3）-------------------------------------
rem   0=同一 / 1=差異あり / 2 以上=比較エラー。2 以上を「差異あり」と扱わないこと。
set TMPD=%TEMP%\ember_fc_selfcheck_%RANDOM%
mkdir "%TMPD%" || (echo [自己診断] 一時領域を作れません & exit /b 90)
echo AAAA> "%TMPD%\a.bin"
echo AAAA> "%TMPD%\a2.bin"
echo BBBB> "%TMPD%\b.bin"

call :fcclass "%TMPD%\a.bin" "%TMPD%\a2.bin" SAME  "同一ファイル"
call :fcclass "%TMPD%\a.bin" "%TMPD%\b.bin"  DIFF  "異なるファイル"
call :fcclass "%TMPD%\a.bin" "%TMPD%\nonexistent.bin" ERROR "存在しないファイル（比較エラー）"
rmdir /s /q "%TMPD%" 2> nul

if %ERRS% NEQ 0 (
  echo == 自己診断: 失敗（%ERRS% 件）
  exit /b 1
)
echo == 自己診断: すべて期待どおり（CTest 判定器 5 件 + fc の分類 3 件）
exit /b 0

rem ---------------------------------------------------------------------------
:expect
rem %1=ログ %2=試験名 %3=期待する終了コード %4=説明
call "%~dp0ctest_verdict.bat" %1 %2 > nul 2>&1
set RC=!errorlevel!
if "!RC!"=="%~3" (
  echo    OK  %~4 : 判定器の終了コード=!RC!
) else (
  echo    NG  %~4 : 判定器の終了コード=!RC!（期待 %~3）
  set /a ERRS+=1
)
exit /b 0

:fcclass
rem %1=ファイル1 %2=ファイル2 %3=期待する分類(SAME/DIFF/ERROR) %4=説明
fc /b %1 %2 > nul 2>&1
set FCRC=!errorlevel!
set CLASS=ERROR
if "!FCRC!"=="0" set CLASS=SAME
if "!FCRC!"=="1" set CLASS=DIFF
if "!CLASS!"=="%~3" (
  echo    OK  fc: %~4 : 終了コード=!FCRC! → !CLASS!
) else (
  echo    NG  fc: %~4 : 終了コード=!FCRC! → !CLASS!（期待 %~3）
  set /a ERRS+=1
)
exit /b 0
