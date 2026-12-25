@echo off
setlocal
set "CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "%CSC%" set "CSC=%WINDIR%\Microsoft.NET\Framework\v4.0.30319\csc.exe"
if not exist "%CSC%" (
  echo csc.exe not found
  exit /b 1
)
echo [1/2] Build CLI: ch32_audio_cfg.exe
"%CSC%" /nologo /target:exe /optimize+ /out:ch32_audio_cfg.exe /r:System.Windows.Forms.dll /r:System.Drawing.dll Program.cs
if errorlevel 1 exit /b 1
echo [2/2] Build GUI: ch32_audio_cfg_gui.exe
"%CSC%" /nologo /target:winexe /define:WINDOWS_GUI /optimize+ /out:ch32_audio_cfg_gui.exe /r:System.Windows.Forms.dll /r:System.Drawing.dll Program.cs
if errorlevel 1 exit /b 1
echo Done: ch32_audio_cfg.exe (CLI, also supports gui) and ch32_audio_cfg_gui.exe (GUI only)
