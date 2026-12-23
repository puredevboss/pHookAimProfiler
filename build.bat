@echo off
rem Builds pHook Aim Profiler 3D with MinGW g++ (WinLibs). Needs Windows 10+.
g++ -O2 -static -mwindows -municode aimprofiler3d.cpp -o pHookAimProfiler.exe ^
  -ld3d11 -ldxgi -ld3dcompiler -ld2d1 -ldwrite -luuid -lole32 -luser32 -lgdi32 -lwinmm
