@echo off
REM ============================================================
REM  sync-to-github.bat
REM  One-click sync of this folder to GitHub (standard git push)
REM  Repo: https://github.com/Wangjinchengdhd/drone-project-docs
REM  Usage: double-click this file. First push opens a browser
REM         login window (Git Credential Manager) - sign in once.
REM ============================================================
setlocal
cd /d "%~dp0"

REM Clear any injected proxy variables that would break git
set http_proxy=
set https_proxy=
set HTTP_PROXY=
set HTTPS_PROXY=
set ALL_PROXY=
set all_proxy=

git config core.autocrlf true
git config http.proxy ""
git config credential.helper manager

echo [1/4] Fetching remote state...
git fetch origin main
if errorlevel 1 (
    echo     Fetch failed - check your network. Trying to continue anyway.
    goto SYNC
)

echo [2/4] Aligning local history with remote (files are NOT touched)...
git reset --mixed origin/main

:SYNC
echo [3/4] Committing local changes...
git add -A
git commit -m "docs: sync update" >nul 2>&1
if errorlevel 1 echo     (no changes to commit)

echo [4/4] Pushing to GitHub...
git push -u origin main
if errorlevel 1 goto PUSHFAIL

echo.
echo ============================================================
echo  DONE - https://github.com/Wangjinchengdhd/drone-project-docs
echo ============================================================
goto END

:PUSHFAIL
echo.
echo PUSH FAILED.
echo  - If a login window appeared, sign in and run this script again.
echo  - If it said "rejected", just run this script again.

:END
echo.
pause
