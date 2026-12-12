@echo off
setlocal
cd /d "%~dp0"
set "NVC=nvc"
where nvc >nul 2>nul || set "NVC=C:\Program Files\NVC\bin\nvc.exe"
if not "%NVC%"=="nvc" if not exist "%NVC%" (
  echo NVC bulunamadi. https://www.nickg.me.uk/nvc adresinden kurunuz.
  pause
  exit /b 1
)
if not "%~1"=="" (call :kos %1 %2 & goto son)
call :kos arch tb_pme_pkg
call :kos encoder tb_encoder
call :kos estimator tb_estimator
call :kos pid tb_pid
call :kos plant tb_dc_motor
call :kos top tb_top
call :kos top_all tb_top_all
:son
if "%PME_NOPAUSE%"=="" pause
exit /b 0

:kos
set "FILES="
for /f "usebackq eol=# tokens=*" %%f in ("sim\%1.f") do call set "FILES=%%FILES%% %%f"
if not exist "build\top" mkdir "build\top"
if not exist "build\%1" mkdir "build\%1"
echo.
echo === %2 calistiriliyor ===
"%NVC%" --std=2008 "--work=work:build/%1/work" -a %FILES% -e %2 -r
if errorlevel 1 (echo [KALDI] %2) else (echo [GECTI] %2)
exit /b 0
