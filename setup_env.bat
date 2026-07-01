@echo off
:: ============================================================
:: setup_env.bat — Configuración del Entorno Virtual
:: Manipulador Robótico Niryo Ned2 | Tarea N°2
:: ELE4001 – Robótica | Universidad de O'Higgins
:: ============================================================
:: Ejecución: Doble clic o desde terminal en la carpeta del proyecto
:: Crea el entorno virtual "venv" e instala todas las dependencias

echo ============================================================
echo  Configuracion del entorno virtual - Niryo Ned2
echo  Tarea N2: Apilamiento Genetico (ADN)
echo ============================================================
echo.

:: Verificar que Python está disponible
python --version >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] Python no encontrado. Instala Python 3.8+ desde https://python.org
    pause
    exit /b 1
)

echo [1/4] Creando entorno virtual "venv"...
python -m venv venv
if %errorlevel% neq 0 (
    echo [ERROR] No se pudo crear el entorno virtual.
    pause
    exit /b 1
)
echo       OK

echo.
echo [2/4] Activando entorno virtual...
call venv\Scripts\activate.bat
echo       OK

echo.
echo [3/4] Actualizando pip...
python -m pip install --upgrade pip --quiet
echo       OK

echo.
echo [4/4] Instalando dependencias (mujoco, numpy, pyniryo)...
pip install -r requirements.txt
if %errorlevel% neq 0 (
    echo [ADVERTENCIA] Alguna dependencia fallo. Revisa los mensajes anteriores.
) else (
    echo       OK
)

echo.
echo ============================================================
echo  Entorno virtual listo.
echo.
echo  Para ACTIVAR el entorno en una nueva terminal:
echo    venv\Scripts\activate
echo.
echo  Para EJECUTAR la simulacion:
echo    python mujocoSimulation.py
echo    python pickandplaceSim.py   (en otra terminal)
echo.
echo  Para EJECUTAR con robot real:
echo    python mujocoSimulation.py
echo    python pickandplaceReal.py  (en otra terminal)
echo ============================================================
echo.
pause
