Import("env")
import os, shutil

os.chdir('html')
target_name = env['PIOENV'].upper()

type = 'tx' if '_TX_' in target_name else 'rx'
is8285 = '-8285' if 'ESP8285' in env['PIOENV'] else ''
has_imu = type == 'rx' and not is8285 and any(
    flag.split('=')[0] == '-DBUILD_SHREW_IMU' for flag in env['BUILD_FLAGS']
)
suffix = '-imu' if has_imu else is8285
chip = 'sx128x' if '-DRADIO_SX128X=1' in env['BUILD_FLAGS'] else 'sx127x' if '-DRADIO_SX127X=1' in env['BUILD_FLAGS'] else 'lr1121' if '-DRADIO_LR1121=1' in env['BUILD_FLAGS'] else ''

try:
    shutil.copy(f'headers/web-{chip}-{type}{suffix}.h', '../include/WebContent.h')
except FileNotFoundError as ex:
    if has_imu or not os.path.isfile('../include/WebContent.h'):
        raise ex
    with open('../include/WebContent.h') as current:
        if '-imu.h' in current.readline():
            raise ex
    print("WARNING: html header files not found in `html/headers` but `../include/WebContent.h` exists, using old `WebContent.h` instead")
