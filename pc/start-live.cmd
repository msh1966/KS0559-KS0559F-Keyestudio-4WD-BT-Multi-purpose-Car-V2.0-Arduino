@echo off
chcp 65001 > nul
setlocal
pushd "%~dp0"
set "MASHYNKA_ENV=%~dp0.venv"
if not exist "%MASHYNKA_ENV%\Scripts\python.exe" (
  where py > nul 2>&1
  if errorlevel 1 (
    python -m venv "%MASHYNKA_ENV%"
  ) else (
    py -3 -m venv "%MASHYNKA_ENV%"
  )
  if errorlevel 1 goto error
)
"%MASHYNKA_ENV%\Scripts\python.exe" -c "import bleak" > nul 2>&1
if errorlevel 1 (
  "%MASHYNKA_ENV%\Scripts\python.exe" -m pip install -r requirements.txt
  if errorlevel 1 goto error
)
"%MASHYNKA_ENV%\Scripts\python.exe" -X utf8 bridge.py %*
if errorlevel 1 goto error
popd
exit /b 0

:error
echo Не вдалося запустити програму. Перевірте Python та повідомлення вище.
pause
popd
exit /b 1
