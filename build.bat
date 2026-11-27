@echo off
rem Builds BasementFloors.dll (the House Cellars RE_Kenshi plugin).
rem Needs the MSVC v142 toolset (Visual Studio 2019 or its Build Tools, x64). Newer toolsets change the layout
rem of the game's classes as KenshiLib sees them - stay on v142.
rem
rem Set these if your folders differ:
rem   VCVARS          vcvars64.bat of Visual Studio 2019
rem   KENSHILIB_DEPS  folder with KenshiLib_Examples_deps\ (KenshiLib headers, Ogre headers, libraries)
rem                   and KenshiLib\ (KenshiLib.lib), as in the KenshiLib examples setup
rem   BOOST_ROOT      boost 1.60 headers (boost_1_60_0)
setlocal
if not defined VCVARS set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not defined KENSHILIB_DEPS set "KENSHILIB_DEPS=%~dp0deps"
if not defined BOOST_ROOT set "BOOST_ROOT=%KENSHILIB_DEPS%\boost_1_60_0"

call "%VCVARS%" >nul
if errorlevel 1 exit /b %errorlevel%

set "ROOT=%~dp0"
if not exist "%ROOT%build" mkdir "%ROOT%build"
pushd "%ROOT%build"

cl /nologo /EHsc /LD /O2 /MD /std:c++14 /utf-8 /W3 /DUNICODE /D_UNICODE ^
  /DBOOST_ALL_NO_LIB /DBOOST_ERROR_CODE_HEADER_ONLY ^
  /I"%KENSHILIB_DEPS%\KenshiLib_Examples_deps\KenshiLib\Include" ^
  /I"%KENSHILIB_DEPS%\KenshiLib_Examples_deps\KenshiLib\Include\ogre" ^
  /I"%BOOST_ROOT%" ^
  /FoBasementFloors.obj "%ROOT%src\dllmain.cpp" ^
  /link /LIBPATH:"%KENSHILIB_DEPS%\KenshiLib" /LIBPATH:"%KENSHILIB_DEPS%\KenshiLib_Examples_deps\KenshiLib\Libraries" ^
  KenshiLib.lib OgreMain_x64.lib ^
  /OUT:"%ROOT%build\BasementFloors.dll"
set "RESULT=%errorlevel%"
popd
exit /b %RESULT%
