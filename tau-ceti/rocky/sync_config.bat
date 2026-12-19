@echo off
rem Copies rocky\robot_config.h into every Rocky sketch folder.
rem Arduino only compiles files inside a sketch's own folder, so each sketch
rem needs its own copy. Always edit the one in rocky\, then run this.
cd /d "%~dp0"
for %%d in (rocky_leg_cal rocky_balance_test rocky_com_measure rocky_walk rocky_slow_pose rocky_straight_out) do (
  copy /Y robot_config.h %%d\robot_config.h >nul && echo updated %%d\robot_config.h
)
pause
