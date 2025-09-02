@echo off
REM Build script for drift simulation
REM Requires a C++ compiler (g++, clang++, or MSVC)

echo ================================================================================
echo Building Drift Physics Simulation...
echo ================================================================================

REM Check for g++ (MinGW)
where g++ >nul 2>nul
if %errorlevel% == 0 (
    echo Found g++ compiler
    echo Compiling with g++...
    g++ -std=c++11 -I./include -O2 -o drift_sim.exe drift_simulation.cpp
    if %errorlevel% == 0 (
        echo Build successful! Run drift_sim.exe to start the simulation.
    ) else (
        echo Build failed with g++
    )
    goto end
)

REM Check for clang++
where clang++ >nul 2>nul
if %errorlevel% == 0 (
    echo Found clang++ compiler
    echo Compiling with clang++...
    clang++ -std=c++11 -I./include -O2 -o drift_sim.exe drift_simulation.cpp
    if %errorlevel% == 0 (
        echo Build successful! Run drift_sim.exe to start the simulation.
    ) else (
        echo Build failed with clang++
    )
    goto end
)

REM Try MSVC (cl.exe)
where cl >nul 2>nul
if %errorlevel% == 0 (
    echo Found MSVC compiler
    echo Compiling with MSVC...
    cl /std:c++11 /I.\include /O2 /Fe:drift_sim.exe drift_simulation.cpp
    if %errorlevel% == 0 (
        echo Build successful! Run drift_sim.exe to start the simulation.
    ) else (
        echo Build failed with MSVC
    )
    goto end
)

echo No C++ compiler found!
echo Please install one of the following:
echo - MinGW-w64 (g++)
echo - LLVM/Clang
echo - Visual Studio Build Tools (MSVC)

:end
pause
