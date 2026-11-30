@echo off
setlocal
title Gemelo Digital Inteligente UNT - Motor Nativo C++17 + OpenGL 3.3 Core
cd /d "%~dp0"
set "NEED_BUILD=0"
if not exist "build\gemelo_unt.exe" set "NEED_BUILD=1"
if not exist "build\glew32.dll" set "NEED_BUILD=1"
if not exist "build\espeak-ng-data\phontab" set "NEED_BUILD=1"
if "%NEED_BUILD%"=="1" (
    set "PATH=C:\msys64\ucrt64\bin;%PATH%"
    echo [INFO] Compilando motor C++17 + OpenGL 3.3 Core con Ninja y empaquetando DLLs standalone...
    cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j
)
echo [OK] Iniciando Gemelo Digital UNT standalone (Ciencias Economicas I - 3 Pisos)...
"build\gemelo_unt.exe" %*
endlocal
