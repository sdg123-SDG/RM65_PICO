@echo off
rem The task folder name is in task_name.txt (edit that file to change the save folder)
"E:\SDG-VLA\RM65_PICO\.venv\Scripts\python.exe" -u "%~dp0start_collect.py" --task-file "%~dp0task_name.txt" %*
set "collect_exit=%errorlevel%"
pause
exit /b %collect_exit%
