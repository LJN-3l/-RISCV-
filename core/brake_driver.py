"""Use an isolated driver with a monotonic reverse-pulse deadline for crosswalk mode."""
from pathlib import Path
from crosswalk_gate import Settings

def driver_command(here,cfg,crosswalk=True):
    settings=Settings()
    if crosswalk:
        exe=Path(here)/'brake_driver_ws/install/duoia_mapping_driver/lib/duoia_mapping_driver/mapping_driver'
        if not exe.is_file():raise RuntimeError('Crosswalk brake driver is not installed; do not use the old unrestricted driver')
        command=[str(exe)]
    else:command=['ros2','run','duoia_mapping_driver','mapping_driver']
    command+=['--ros-args','-r','/teleop_cmd_vel:=/forward/pwm','-r','/car_cmd_vel:=/forward/disabled',
              '-p','enable_startup_boost:=false','-p','command_timeout:=0.5',
              '-p','motor_pwm_min:='+str(settings.brake_pwm if crosswalk else 1500),
              '-p','motor_pwm_max:='+str(cfg.forward_max),'-p','servo_pwm_min:=1100','-p','servo_pwm_max:=1900']
    if crosswalk:command+=['-p','reverse_pulse_limit_seconds:='+str(settings.brake_seconds)]
    return command
