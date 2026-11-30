@echo off
chcp 65001 >nul
echo ============================================================================
echo  PREPARADOR SEGURO DE REPOSITORIO GITHUB - GEMELO DIGITAL UNT
echo  Verifica que NINGUNA API key (.env) entre al commit antes de inicializar.
echo ============================================================================
cd /d "%~dp0"
if not exist ".git" (
    git init
    git lfs install
)
git status --short
echo.
echo [SEGURIDAD] Verificando que motor_cpp_opengl/.env este ignorado por Git:
git check-ignore -v motor_cpp_opengl/.env
echo.
echo Para subir a tu repositorio nuevo en GitHub ejecuta:
echo   git add .
echo   git commit -m "Gemelo Digital Inteligente UNT - C++17 OpenGL 3.3 Core + Activos 3D"
echo   git branch -M main
echo   git remote add origin https://github.com/TU_USUARIO/gemelo-digital-unt.git
echo   git push -u origin main
pause
