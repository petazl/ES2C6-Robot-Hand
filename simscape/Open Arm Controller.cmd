@echo off
setlocal
if exist "%~dp0arm_java\jdk8u514-b01-jre\bin\server\jvm.dll" set "MATLAB_JAVA=%~dp0arm_java\jdk8u514-b01-jre"
start "" "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -sd "%~dp0." -r "arm_controller"
