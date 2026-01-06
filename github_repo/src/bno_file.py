import os.path
import time
import traceback

import board
import adafruit_bno055

from log import logger

offsets_file = 'old_files/bno_calibration_offsets.txt'


class SafeBNO:
    def __init__(self):
        self.BNO = None
        self.euler = None

    def init_bno(self):
        while True:
            try:
                self.BNO = adafruit_bno055.BNO055_I2C(board.I2C())
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
            else:
                break

    def get_calib_status(self):
        while True:
            try:
                cal = self.BNO.calibration_status[3]
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()
            else:
                return cal

    def get_euler(self):
        while True:
            try:
                self.euler = self.BNO.euler
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()
            else:
                break

    def get_euler_heading(self):
        while True:
            try:
                self.get_euler()
                heading = self.euler[0]
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()
            else:
                return heading

    def get_euler_roll_pitch(self):
        while True:
            try:
                self.get_euler()
                roll_pitch = self.euler[1], self.euler[2]
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()
            else:
                return roll_pitch

    def check_offsets(self):
        return os.path.exists(offsets_file)

    def assign_offsets(self, offsets):
        logger.debug(f'Offsets : {offsets}')
        while True:
            try:
                self.BNO.offsets_gyroscope = offsets[0]
                self.BNO.offsets_accelerometer = offsets[1]
                self.BNO.offsets_magnetometer = offsets[2]
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()
            else:
                logger.debug(f'Offsets are set: {offsets}')
                break

    def calibrate_all(self):
        logger.info('Starting calibration')
        while True:
            try:
                if self.BNO.calibration_status[0] == self.BNO.calibration_status[1] == self.BNO.calibration_status[2] == \
                        self.BNO.calibration_status[3] == 3:
                    logger.info('BNO is calibrated')
                    break
                else:
                    logger.info(
                        f'BNO calibration - sys:{self.BNO.calibration_status[0]} gyro:{self.BNO.calibration_status[1]} '
                        f'acc:{self.BNO.calibration_status[2]} mag:{self.BNO.calibration_status[3]}')
                time.sleep(1)
            except KeyboardInterrupt:
                break
            except:
                logger.error(traceback.format_exc())
                self.init_bno()

        with open(offsets_file, 'w') as of:
            offsets = (self.BNO.offsets_gyroscope, self.BNO.offsets_accelerometer, self.BNO.offsets_magnetometer)
            of.write(str(offsets))

        return offsets

    def read_offsets_from_file(self):
        if self.check_offsets():
            with open(offsets_file, 'r') as of:
                offsets = eval(of.read())
                self.assign_offsets(offsets)
        else:
            logger.info('No offsets has been found')
            offsets = self.calibrate_all()
            self.assign_offsets(offsets)
        logger.info('Offsets are set')

# bno = SafeBNO()
# while True:
#    print(bno.get_euler_heading()) 
#    time.sleep(0.1)
