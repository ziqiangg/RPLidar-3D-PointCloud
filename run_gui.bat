@echo off
rem 청미프 라이다 도구(GUI) 켜기 — 더블클릭하세요
chcp 65001 >nul
cd /d "%~dp0"

set PY=
py -c "import sys" >nul 2>&1 && set PY=py
if not defined PY python -c "import sys" >nul 2>&1 && set PY=python
if not defined PY (
  echo 파이썬을 찾지 못했어요. python.org에서 파이썬을 설치해 주세요.
  pause
  exit /b 1
)

%PY% -c "import tkinter" >nul 2>&1
if errorlevel 1 (
  echo 이 파이썬에는 tkinter가 없어요.
  echo 파이썬 설치 때 tcl/tk 옵션이 필요해요. 설치 프로그램에서 Modify를 눌러 tcl/tk and IDLE을 켜 주세요.
  pause
  exit /b 1
)

%PY% laptop\gui.py
if errorlevel 1 (
  echo.
  echo GUI가 오류로 꺼졌어요. 위 내용을 확인하세요.
  echo 패키지가 없다는 오류면: %PY% -m pip install -r requirements_laptop.txt
  pause
)
