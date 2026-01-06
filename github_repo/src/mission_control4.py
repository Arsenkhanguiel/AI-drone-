import math
import numpy as np
from load_conf import load_conf
# from bno_file import SafeBNO
from threads import SimpleThread
import time
from simple_pid import PID
from statistics import mean
from log import logger
from serial_communication import ctrl, StartModes, flight_mode, FlightModes, alt_setpoint
from flow_and_detection_new4 import CameraThread

telemetry_headers = ['heading', 'r_angle', 'p_angle', 'act_pressure', 'alt_sp', 'acc_short',
                     'acc_long',"compass"]

config = load_conf('data.json')
print(config)
opt_control = config['opt_control_method']
det_control = config['det_control_method']
# fields_of_view = config['camera_fovs']  # [45, 65]

default_opt_pos_pid = config['opt_pos_pid']
default_opt_speed_pid = config['opt_speed_pid']

default_det_pos_pid = config['det_pos_pid']
default_det_speed_pid = config['det_speed_pid']

# default_det_pid = config['det_pid']  # [22, 0.18, 32]
default_yaw_pid = config['heading_pid']  # [3, 0, 0]

# opt_output_limits = {'stabilization': config['opt_pid_limit'][0], 'movement': config['opt_pid_limit'][1]}
# det_output_limit = config['det_pid_limit']
yaw_output_limit = config['yaw_pid_limit']

alt_cfs = config['altitude_coefficients']
last_vector = None
angle_dif_list = []

# Define the system dynamics
# for optical flow
mass = config['mass']
A_opt = np.array([[0, 1], [0, 0]])
B_opt = np.array([[0], [1 / mass]])
Q_opt = np.diag(config['Q_opt'])  # State cost matrix
R_opt = config['R_opt']  # Control cost matrix
K_opt = None

# for detection
A_det = np.array([[0, 1], [0, 0]])
B_det = np.array([[0], [1 / mass]])
Q_det = np.diag(config['Q_det'])  # State cost matrix
R_det = config['R_det']  # Control cost matrix
K_det = None

# K, _, _ = control.lqr(A, B, Q, R)
max_pwm = config['lqr_max_pwm']
max_ctrl = config['lqr_max_ctrl']

static_counter = 0
ctrl_offset = [0, 0]
i_term_x_opt = 0
i_term_y_opt = 0
i_term_x_det = 0
i_term_y_det = 0
ki_opt = config['ki_opt']
ki_det = config['ki_det']

max_ctrl_change_rate = 50
max_ctrl_angle = 30

last_alt_interval = [0, 40]
#posvel = open(f'pos_vel{time.time()}.csv','w')
det_timer = 0
fix_timer = 0

sp = 0
speeds_vect = []


def clip(sig):
    if sig > 500:
        sig = 500
    elif sig < -500:
        sig = -500
    return sig


def angle_dif(a1, a2):
    dif = a2 - a1
    if dif > 180:
        dif = dif - 360
    if dif < -180:
        dif = dif + 360
    return dif


def map_custom_to_pwm(control_input, max_ctrl, max_pwm):
    pwm = 500
    pwm_min = -max_pwm  # Minimum PWM value in microseconds
    pwm_max = max_pwm  # Maximum PWM value in microseconds
    control_min = -max_ctrl
    control_max = max_ctrl

    # Ensure control_input is within the control range
    control_input = max(control_min, min(control_input, control_max))

    # Map control_input to PWM range
    pwm_signal = int(((control_input - control_min) / (control_max - control_min)) * (2 * pwm) - pwm)
    pwm_signal = max(min(pwm_max, pwm_signal), pwm_min)

    return pwm_signal


def find_altitude(pressure):
    # sea level altitude
    return (288.15 / 0.0065) * (1 - (pressure / 101325) ** ((8.31432 * 0.0065) / (9.80665 * 0.0289644)))
    # return (t0 / l) * (1 - (pressure / p0) ** ((r * l) / (g * m)))


def find_pressure(alt):
    return 101325 * (1 - (0.0065 * alt / 288.15)) ** ((9.80665 * 0.0289644) / (8.31432 * 0.0065))


def gen_thread(thread, params):
    return thread(*params)


class MissionControl:
    def __init__(self, com):
        self.stable_det_ctr = 0
        self.com = com
        self.hit_the_ground = None
        self.altitude = None
        self.armed = False
        self.tookoff = False
        self.mode = 2
        self.telemetry_variables = {}
        self.ground_pressure = None
        self.ground_altitude = None  # find_altitude(self.ground_pressure)

        self.rate_mem = []
        self.high_diff_ctr = 0
        self.subtrim_values = [0, 0, 0]

        for telemetry_header in telemetry_headers:
            self.telemetry_variables[telemetry_header] = 0.0

        self.optflow_thread = None
        self.opt_ctrl_thread = None
        self.height_thread = None
        self.telemetry_thread = None
        self.detect_thread = None
        self.detect_thread_ctrl = None
        self.yaw_thread = None
        self.camera_thread = None
        self.vid_thread = None
        self.bno_angles_thread = None

        self.x_pos_pid = None
        self.y_pos_pid = None
        self.x_speed_pid = None
        self.y_speed_pid = None

        self.x_det_pos_pid = None
        self.y_det_pos_pid = None
        self.x_det_speed_pid = None
        self.y_det_speed_pid = None

        self.yaw_pid = None
        self.yaw_output = 0
        self.yaw_lock = 0

        self.ctrl_x = 0
        self.ctrl_y = 0
        self.throttle = 0
        self.last_movement = None

        self.path_coordinates = {'x': 0, 'y': 0}
        self.desired_coordinates = {'x': np.array([0.0, 0.0]), 'y': np.array([0.0, 0.0])}

        self.stable_det = False
        self.norm_vector = None

        self.shit_k = None
        self.optflow_speeds = [[],[]]

        # self.BNO = SafeBNO()

    def initial_setup(self):
        timer = time.time()
        logger.info('Initial setup')
        # read serial for 3 secunds
        while time.time() - timer < 3:
            self.read_telemetry_loop()
        while True:
            self.ground_pressure = self.telemetry_variables.get('act_pressure')
            self.ground_altitude = find_altitude(self.ground_pressure)
            if self.ground_altitude < 0:
                logger.error('Negative ground altitude')
                continue
            self.find_drone_alt()
            # if self.altitude < 0 or self.altitude > 1:
            #     logger.error('Invalid altitude ' + str(self.altitude))
            #     continue
            self.detect_landing()
            logger.info('Done!')
            break

    '''
    Telemetry stuff 
    '''

    def find_drone_alt(self):
        alt = find_altitude(self.telemetry_variables.get('act_pressure'))
        self.altitude = alt - self.ground_altitude + 0.01

    def detect_landing(self):
        if self.telemetry_variables.get('acc_short') - self.telemetry_variables.get(
                'acc_long') > 1000:
            self.high_diff_ctr += 1
        else:
            self.high_diff_ctr = 0

        if self.high_diff_ctr < 3:
            self.hit_the_ground = self.telemetry_variables.get('acc_short') - self.telemetry_variables.get(
                'acc_long') > 4000
            if self.hit_the_ground:
                logger.debug(self.telemetry_variables.get('acc_short') - self.telemetry_variables.get(
                    'acc_long'))

    def read_telemetry_loop(self):
        ctr = 0
        try:
            while True:
                line = self.com.serial_readline()
                if line:
                    try:
                        l_d = line.decode('utf-8')
                    except:
                        continue
                    else:
                        msg = l_d.split(':')
                        if msg[0] in self.telemetry_variables:
                            try:
                                self.telemetry_variables[msg[0]] = float(msg[1])
                            except:
                                logger.error('Byte error')
                        ctr += 1
                        if ctr == len(telemetry_headers):
                            if not self.hit_the_ground and self.mode == FlightModes.LAND.value:
                                self.detect_landing()
                            if self.altitude is not None:
                                self.find_drone_alt()
                            if self.optflow_thread:
                                self.optflow_thread.set_angle(self.telemetry_variables['heading'])
                            break
        except KeyboardInterrupt:
            self.com.close_port()

    def start_telemetry(self):
        self.telemetry_thread = gen_thread(SimpleThread, (self.read_telemetry_loop, None))
        self.telemetry_thread.start()

    def stop_telemetry(self):
        if self.telemetry_thread is not None:
            if self.telemetry_thread.is_alive():
                self.telemetry_thread.stop()

    def set_vid_text(self):
        # print('set')
        # if self.x_pid_det:
        #     det_pid = self.x_pid_det.tunings
        # else:
        det_pid = []

        # if self.x_pid_opt:
        #     opt_pid = self.x_pid_opt.tunings
        # else:
        opt_pid = []

        self.detect_thread.set_text_values(self.altitude, (self.ctrl_x, self.ctrl_y), self.norm_vector, self.stable_det,
                                           opt_pid, det_pid, Q_det, R_det, opt_control, det_control)

    def start_vid_text(self):
        self.vid_thread = gen_thread(SimpleThread, (self.set_vid_text, 0.1))
        self.vid_thread.start()

    '''
    Control commands
    '''

    def arm(self):
        if self.mode != FlightModes.ALT.value:
            logger.warning('Mode not armable')
        elif not self.armed:
            self.com.serial_w(ctrl(s=StartModes.ARMED.value, throttle=-500))
            self.armed = True
            logger.info('Armed')
        else:
            logger.info('Armed')

    def disarm(self):
        if self.tookoff:
            logger.warning('Drone in flight')
        elif self.armed:
            self.com.serial_w(ctrl(s=StartModes.DISARMED.value))
            self.armed = False
            self.tookoff = False
            logger.info('Disarmed')
        else:
            logger.info('Disarmed')

    def takeoff(self):
        if not self.armed:
            logger.warning('Not armed')
        else:
            if not self.tookoff:
                for i in range(51):
                    self.com.serial_w(ctrl(throttle=-500 + i * 10))
                    time.sleep(0.02)
                self.tookoff = True
                logger.info('Did takeoff')
            else:
                logger.warning('Already flying')

    def set_mode(self, mode):
        if self.mode != mode.value:
            self.mode = mode.value
            self.com.serial_w(flight_mode(mode.value))
        else:
            logger.warning('Already that mode')

    def set_altitude_setpoint(self, altitude):
        if not self.tookoff:
            logger.warning('Drone Must fly')
        else:
            try:
                sp = int(find_pressure(self.ground_altitude + altitude))
            except:
                logger.critical(f'Bad barometer')
            else:
                if sp > 101325 or sp < 50000:
                    logger.critical(f'Bad barometer {sp} pa')
                    return False
                self.com.serial_w(alt_setpoint(sp))
                return True

    def arm_and_takeoff(self, altitude=None):
        if altitude is None:
            altitude = config['takeoff_altitude']
        self.arm()
        time.sleep(3)
        self.takeoff()
        self.set_altitude_setpoint(altitude)
        ctr = 0
        while True:
            if abs(altitude - self.altitude) < 2.5:
                ctr += 1
            if ctr >= 5:
                break
            time.sleep(0.2)
            print(f'alt is {self.altitude}')
        # while altitude - self.altitude > 1:
        # print(self.altitude)
        #    time.sleep(0.3)
        #    pass
        # time.sleep(15)
        logger.info(f"Drone's altitude is {self.altitude} meters")

    def clear_control(self):
        self.com.serial_w(ctrl())

    def lin_descent_pressure(self):
        self.set_mode(FlightModes.LAND)
        rate = 5.25
        descent_pid = PID(0.4, 0.0, 0.2, setpoint=0)
        descent_pid.output_limits = (0, 2)
        last_pressure = self.telemetry_variables.get('act_pressure')
        timer_des = time.time()

        while not self.hit_the_ground:
            dt = time.time() - timer_des
            if dt == 0:
                continue
            descend_rate = (self.telemetry_variables.get('act_pressure') - last_pressure) / dt

            if len(self.rate_mem) < 10:
                self.rate_mem.append(descend_rate)
                last_pressure = self.telemetry_variables.get('act_pressure')
                timer_des = time.time()
                continue

            self.rate_mem.pop(0)
            self.rate_mem.append(descend_rate)

            error = rate - mean(self.rate_mem)
            press_ctrl = int(descent_pid(-error))

            self.com.serial_w(alt_setpoint(int(self.telemetry_variables.get('alt_sp') + press_ctrl)))

            last_pressure = self.telemetry_variables.get('act_pressure')
            timer_des = time.time()
            time.sleep(0.1)
        self.tookoff = False

    def lin_descent_pressure_fast(self, pressure_step=50):
        new_sp = self.telemetry_variables.get('act_pressure') + pressure_step
        self.com.serial_w(alt_setpoint(int(new_sp)))
        print('init pressure', new_sp)

        while self.altitude > 3:
            if new_sp - self.telemetry_variables.get('act_pressure') < pressure_step:
                print('diff', new_sp - self.telemetry_variables.get('act_pressure'))
                new_sp = new_sp + pressure_step
                self.com.serial_w(alt_setpoint(int(new_sp)))
                print('new sp', new_sp)

            else:
                print('diff', new_sp - self.telemetry_variables.get('act_pressure'))

            time.sleep(0.1)

        self.tookoff = False
    
    def start_descent(self, throttle=0):
        self.throttle = throttle

#     def start_lock_heading_absolute(self, setpoint_value, pid=None):
#         if not pid:
#             pid = default_yaw_pid
#         # Average heading over n readings for stability
#         n = 10
#         heading_sum = 0
#         for _ in range(n):
#             heading_sum += self.BNO.get_euler_heading()
#             time.sleep(0.01)
#         avg_heading = heading_sum / n
#         logger.debug(f'Average heading: {avg_heading}')

#         # Set yaw lock and initialize PID controller
#         self.yaw_lock = setpoint_value
#         self.yaw_pid = PID(pid[0], pid[1], pid[2], setpoint=0, output_limits=(-yaw_output_limit, yaw_output_limit))

#         # Start yaw control thread
#         self.yaw_thread = gen_thread(SimpleThread, (self.send_yaw_control_bno, 0.2))
#         self.yaw_thread.start()

# def start_lock_heading_relative(self, lock=None, pid=None):
#     if not pid:
#         pid = default_yaw_pid
#     if not lock:
#         lock = self.BNO.get_euler_heading()
#     self.yaw_lock = lock
#     self.yaw_pid = PID(pid[0], pid[1], pid[2], setpoint=0, output_limits=(-yaw_output_limit, yaw_output_limit))

#     # Start yaw control thread
#     self.yaw_thread = gen_thread(SimpleThread, (self.send_yaw_control_bno, 0.2))
#     self.yaw_thread.start()

# def stop_lock_heading(self):
#     if self.yaw_thread is not None and self.yaw_thread.is_alive():
#         self.yaw_thread.stop()

# def send_yaw_control_bno(self):
#     global angle_dif_list
#     while not self.yaw_thread.stopped():
#         # Calculate angle difference
#         angle = angle_dif(self.yaw_lock, self.BNO.get_euler_heading())
#         angle_dif_list.append(angle)
#         if len(angle_dif_list) > 5:
#             angle_dif_list.pop(0)
#         filtered_dif = sum(angle_dif_list) / len(angle_dif_list)
        
#         # Compute PID control output
#         control_ = self.yaw_pid(filtered_dif)
#         self.yaw_output = control_
        
#         # Update angle in detection thread
#         if self.detect_thread:
#             self.detect_thread.set_angle(filtered_dif)
        
#         # Send control signal
#         self.com.serial_w(
#             ctrl(roll=clip(self.ctrl_x), pitch=clip(self.ctrl_y), yaw=clip(self.yaw_output), throttle=self.throttle)
#         )
#         time.sleep(0.2)    

    # def start_lock_heading_absolute(self, setpoint_value, pid=None):
    #     if not pid:
    #         pid = default_yaw_pid
    #     n = 10
    #     heading = self.BNO.get_euler_heading()
    #     for i in range(n):
    #         heading = heading + self.BNO.get_euler_heading()
    #     avg_heading = heading / n
    #     logger.debug(f'avg heading{avg_heading}')
    #
    #     self.yaw_lock = setpoint_value
    #     self.yaw_pid = PID(pid[0], pid[1], pid[2], setpoint=0, output_limits=(-yaw_output_limit, yaw_output_limit))
    #
    #     self.yaw_thread = gen_thread(SimpleThread, (self.send_yaw_control_bno, 0.2))
    #     self.yaw_thread.start()

    # def start_lock_heading_relative(self, lock=None, pid=None):
    #     if not pid:
    #         pid = default_yaw_pid
    #     if not lock:
    #         lock = self.BNO.get_euler_heading()
    #     self.yaw_lock = lock
    #     self.yaw_pid = PID(pid[0], pid[1], pid[2], setpoint=0, output_limits=(-yaw_output_limit, yaw_output_limit))
    #
    #     self.yaw_thread = gen_thread(SimpleThread, (self.send_yaw_control_bno, 0.2))
    #     self.yaw_thread.start()

    # def stop_lock_heading(self):
    #     if self.yaw_thread is not None:
    #         if self.yaw_thread.is_alive():
    #             self.yaw_thread.stop()

    # def send_yaw_control_bno(self):
    #     angle = angle_dif(self.yaw_lock, self.BNO.get_euler_heading())
    #     angle_dif_list.append(angle)
    #     if len(angle_dif_list) > 5:
    #         angle_dif_list.pop(0)
    #     filtered_dif = sum(angle_dif_list) / len(angle_dif_list)
    #     control_ = self.yaw_pid(filtered_dif)
    #     self.detect_thread.set_angle(filtered_dif)
    #     self.yaw_output = control_
    #
    # '''
    # simple movement
    # '''
    #
    # def subtrim(self, roll=0, pitch=0, throttle=0):
    #     self.subtrim_values = [roll, -pitch, throttle]
    #
    # def fly_forward(self, intensity):
    #     if not self.armed or not self.tookoff or self.mode != FlightModes.ALT.value:
    #         logger.warning('Drone must be in flight in alt mode')
    #     else:
    #         if 0 < intensity <= 100:
    #             self.com.serial_w(ctrl(roll=self.subtrim_values[0], pitch=-intensity * 5 + self.subtrim_values[1],
    #                                    throttle=self.subtrim_values[2]))
    #         else:
    #             logger.warning('Intensity must be in %')
    #
    # def fly_backward(self, intensity):
    #     if not self.armed or not self.tookoff or self.mode != FlightModes.ALT.value:
    #         logger.warning('Drone must be in flight in alt mode')
    #     else:
    #         if 0 < intensity <= 100:
    #             self.com.serial_w(ctrl(roll=self.subtrim_values[0], pitch=intensity * 5 + self.subtrim_values[1],
    #                                    throttle=self.subtrim_values[2]))
    #         else:
    #             logger.warning('Intensity must be in %')
    #
    # def fly_right(self, intensity):
    #     if not self.armed or not self.tookoff or self.mode != FlightModes.ALT.value:
    #         logger.warning('Drone must be in flight in alt mode')
    #     else:
    #         if 0 < intensity <= 100:
    #             self.com.serial_w(ctrl(roll=intensity * 5 + self.subtrim_values[0], pitch=self.subtrim_values[1],
    #                                    throttle=self.subtrim_values[2]))
    #         else:
    #             logger.warning('Intensity must be in %')
    #
    # def fly_left(self, intensity):
    #     if not self.armed or not self.tookoff or self.mode != FlightModes.ALT.value:
    #         logger.warning('Drone must be in flight in alt mode')
    #     else:
    #         if 0 < intensity <= 100:
    #             self.com.serial_w(ctrl(roll=-intensity * 5 + self.subtrim_values[0], pitch=self.subtrim_values[1],
    #                                    throttle=self.subtrim_values[2]))
    #         else:
    #             logger.warning('Intensity must be in %')
    #
    # def clear_control_subtrim(self):
    #     self.com.serial_w(ctrl(roll=self.subtrim_values[0], pitch=self.subtrim_values[1],
    #                            throttle=self.subtrim_values[2]))

    '''
    Camera thread
    '''

    def init_camera_thread(self):
        global K_det
        global K_opt
 
        # create camera thread object
        self.camera_thread = gen_thread(CameraThread, (alt_cfs['hor'], alt_cfs['vert'],self.telemetry_variables,))
        self.optflow_thread = self.detect_thread = self.camera_thread
        self.camera_thread.start()

        # wait camera thread to initialize
        while not self.camera_thread.initialized:
            time.sleep(0.1)
        print("Camera thread initialized")

        # for LQR
        import control
        K_opt, _, _ = control.lqr(A_opt, B_opt, Q_opt, R_opt)
        K_det, _, _ = control.lqr(A_det, B_det, Q_det, R_det)

    '''
    Optical Flow
    '''

    def init_optical_stabilization(self, pos_pid=None, speed_pid=None):
        if opt_control == 'pid':
            if pos_pid is None:
                pos_pid = default_opt_pos_pid
            if speed_pid is None:
                speed_pid = default_opt_speed_pid

            self.x_pos_pid = PID(pos_pid[0], pos_pid[1], pos_pid[2], setpoint=0)
            self.y_pos_pid = PID(pos_pid[0], pos_pid[1], pos_pid[2], setpoint=0)
            self.x_speed_pid = PID(speed_pid[0], speed_pid[1], speed_pid[2], setpoint=0)
            self.y_speed_pid = PID(speed_pid[0], speed_pid[1], speed_pid[2], setpoint=0)

            self.set_pid_limits(self.x_pos_pid, 15)
            self.set_pid_limits(self.y_pos_pid, 15)

            self.set_pid_limits(self.x_speed_pid, 25)
            self.set_pid_limits(self.y_speed_pid, 25)

        # create thread to send altitude
        if self.height_thread is None:
            self.height_thread = gen_thread(SimpleThread, (self.set_opt_height, 0.05))
            self.height_thread.start()

        # init optflow
        self.optflow_thread.init_optical_flow()

    # def set_opt_pid_limits(self, key):
    #     lim = opt_output_limits.get(key)
    #     self.x_pid_opt.output_limits = (-lim, lim)
    #     self.y_pid_opt.output_limits = (-lim, lim)

    def set_pid_limits(self, pid, lim1, lim2=None):
        if not lim2:
            lim2 = lim1
        pid.output_limits = (-lim1, lim2)

    def set_opt_pwm_limits(self, pwm):
        global max_pwm
        max_pwm = pwm

    def send_opt_controls(self):
        global static_counter
        global i_term_x_opt, i_term_y_opt
        global optflow_speeds

        self.check_config_change()

        ctrl_x = ctrl_y = 0
        if opt_control == 'lqr':
            movements = self.optflow_thread.get_local_movement()
            speed = self.optflow_thread.get_local_speed()

            if abs(movements[0] - self.desired_coordinates['x'][0]) < 17 and abs(
                    movements[1] - self.desired_coordinates['y'][0]) < 17:
                i_term_x_opt += ki_opt * (self.desired_coordinates['x'][0] - movements[0])
                i_term_y_opt += ki_opt * (self.desired_coordinates['y'][0] - movements[1])
            if ki_opt == 0:
                i_term_x_opt = 0
                i_term_y_opt = 0

            self.last_movement = movements
            x_st = np.array([movements[0], speed[0]])
            y_st = np.array([movements[1], speed[1]])
            ctrl_x = map_custom_to_pwm(-np.dot(K_opt, x_st - self.desired_coordinates['x']), max_ctrl, 500)
            ctrl_y = map_custom_to_pwm(-np.dot(K_opt, y_st - self.desired_coordinates['y']), max_ctrl, 500)

        elif opt_control == 'pid':
            movements = self.optflow_thread.get_local_movement()
            speed = self.optflow_thread.get_local_speed()
            
            pos_error_x = -round(self.desired_coordinates['x'][0] - movements[0], 2)
            pos_error_y = -round(self.desired_coordinates['y'][0] - movements[1], 2)
            print('pos_error_x', pos_error_x, 'pos_error_y', pos_error_y)

            speed_sp_x = round(self.x_pos_pid(pos_error_x), 2)
            speed_sp_y = round(self.y_pos_pid(pos_error_y), 2)
            
            if abs(pos_error_x) < 20 and  abs(pos_error_x) > 10 : 
                self.set_pid_limits(self.x_speed_pid, 20)
                # self.set_pid_limits(self.x_pos_pid, 20)
            
                print(20,"xxxxxxxxxxxxxxxxxxxxxxxxxxxxx")
            
            if abs(pos_error_y) < 20 and abs(pos_error_y) > 10:
                self.set_pid_limits(self.y_speed_pid, 20)
                # self.set_pid_limits(self.y_pos_pid, 20)
                print(20,"yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy")
            
            if abs(pos_error_x) <= 10 :
                self.set_pid_limits(self.x_speed_pid, 15)
                # self.set_pid_limits(self.x_pos_pid, 25)
                print(10,"xxxxxxxxxxxxxxxxxxxxxxxxxxxxx")

            if abs(pos_error_y) <= 10: 
                self.set_pid_limits(self.y_speed_pid, 15)
                # self.set_pid_limits(self.y_pos_pid, 25)
                print(10,"yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy")

            if abs(pos_error_x) >= 20:
                self.set_pid_limits(self.x_speed_pid, 25)
                # self.set_pid_limits(self.x_pos_pid, 15)
                print(30,"xxxxxxxxxxxxxxxxxxxxxxxxxxxxx")
            if abs(pos_error_y) >=  20:
                self.set_pid_limits(self.y_speed_pid, 25)
                # self.set_pid_limits(self.y_pos_pid, 15)
                print(30,"yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy")

            print()
            print('speed_sp_x', speed_sp_x, 'speed_sp_y', speed_sp_y)
            

            self.optflow_speeds[0].append(speed[0])
            self.optflow_speeds[1].append(speed[1])
            
            if len(self.optflow_speeds[0]) > 4:
                self.optflow_speeds[0].pop(0)
                
            if len(self.optflow_speeds[1]) > 4:
                self.optflow_speeds[1].pop(0)
            
            speed = np.mean(self.optflow_speeds[0]), np.mean(self.optflow_speeds[1])

            print('speed_x', round(speed[0], 2), 'speed_y', round(speed[1], 2))
            
            speed_error_x = - round(speed_sp_x - speed[0], 2)
            speed_error_y = - round(speed_sp_y - speed[1], 2)
            #print('speed_error_x', speed_error_x, 'speed_error_y', speed_error_y)

            ctrl_x = int(self.x_speed_pid(speed_error_x) * 400 / 30)
            ctrl_y = int(self.y_speed_pid(speed_error_y) * 400 / 30)
        else:
            logger.critical("Wrong control method for optical flow")
            self.ctrl_x = self.ctrl_y = 0

        if ctrl_x - self.ctrl_x > max_ctrl_change_rate:
            self.ctrl_x += max_ctrl_change_rate
        elif ctrl_x - self.ctrl_x < -max_ctrl_change_rate:
            self.ctrl_x -= max_ctrl_change_rate
        else:
            self.ctrl_x = ctrl_x

        if ctrl_y - self.ctrl_y > max_ctrl_change_rate:
            self.ctrl_y += max_ctrl_change_rate
        elif ctrl_y - self.ctrl_y < -max_ctrl_change_rate:
            self.ctrl_y -= max_ctrl_change_rate
        else:
            self.ctrl_y = ctrl_y

       # posvel.write(f'{movements[0]};{movements[1]};{speed[0]};{speed[1]}\n')


        self.com.serial_w(
            ctrl(roll=clip(self.ctrl_x + i_term_x_opt), pitch=clip(self.ctrl_y + i_term_y_opt), yaw=self.yaw_output))

    def check_stability(self, err):
        if opt_control == 'lqr':
            x_mov, y_mov = self.optflow_thread.get_local_movement()
            x_stable = abs(x_mov - self.desired_coordinates['x'][0]) <= err
            y_stable = abs(y_mov - self.desired_coordinates['y'][0]) <= err
        elif opt_control == 'pid':
            x_mov, y_mov = self.optflow_thread.get_local_movement()
            x_stable = abs(x_mov - self.desired_coordinates['x'][0]) <= err
            y_stable = abs(y_mov - self.desired_coordinates['y'][0]) <= err
        return x_stable and y_stable

    def set_opt_height(self):
        # set the altitude in the thread
        self.optflow_thread.set_height(self.altitude)

    def set_opt_pos_setpoints(self, x=0, y=0):
        self.desired_coordinates['x'][0] = x
        self.desired_coordinates['y'][0] = y

    #     # self.x_pid_opt.setpoint = x
    #     # self.y_pid_opt.setpoint = y

    def start_optflow(self):
        self.optflow_thread.clear_movements()
        self.optflow_thread.start_optflow()
        self.opt_ctrl_thread = gen_thread(SimpleThread, (self.send_opt_controls, 0.02))
        self.opt_ctrl_thread.start()

    def pause_optflow(self):
        if self.opt_ctrl_thread is not None:
            if self.opt_ctrl_thread.is_alive():
                self.opt_ctrl_thread.stop()

    def resume_optflow(self):
        movements = self.optflow_thread.get_local_movement()
        if opt_control == 'pid':
            self.set_opt_pos_setpoints(x=movements[0], y=movements[1])
        elif opt_control == 'lqr':
            self.desired_coordinates = {'x': np.array([movements[0], 0.0]), 'y': np.array([movements[1], 0.0])}
        self.opt_ctrl_thread = gen_thread(SimpleThread, (self.send_opt_controls, 0.02))
        self.opt_ctrl_thread.start()

    def stop_optflow(self):
        if self.opt_ctrl_thread is not None:
            if self.opt_ctrl_thread.is_alive():
                self.opt_ctrl_thread.stop()
        if self.height_thread is not None:
            if self.height_thread.is_alive():
                self.height_thread.stop()
        if self.optflow_thread is not None:
            if self.optflow_thread.is_alive():
                self.optflow_thread.stop_optflow()

    '''
    OptFlow movement
    '''
    def fly_xy(self, meters_x,meters_y):

        timeout = 60
        start_time = time.time()
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(, y=self.path_coordinates.get('y') - meters)
            if meters_y < 0:
                self.desired_coordinates['y'][0] -= abs(meters_y)
            elif meters_y> 0:
                self.desired_coordinates['y'][0] += abs(meters_y)
            
            if meters_x < 0:
                self.desired_coordinates['x'][0] -= abs(meters_x)
            elif meters_x > 0:
                self.desired_coordinates['x'][0] += abs(meters_x)

            while not self.check_stability(config['opt_stability_range']) :
                if time.time() -start_time > timeout:
                    break
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['y'] -= meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            if meters_y < 0:
                self.desired_coordinates['y'][0] -= abs(meters_y)
            elif meters_y> 0:
                self.desired_coordinates['y'][0] += abs(meters_y)
            
            if meters_x < 0:
                self.desired_coordinates['x'][0] -= abs(meters_x)
            elif meters_x > 0:
                self.desired_coordinates['x'][0] += abs(meters_x)
            while not self.check_stability(config['opt_stability_range']) :
                if time.time() - start_time > timeout:
                    break
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    def fly_forward_m(self, meters):
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(, y=self.path_coordinates.get('y') - meters)
            self.desired_coordinates['y'][0] -= meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['y'] -= meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            self.desired_coordinates['y'][0] -= meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    def fly_backward_m(self, meters):
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(x=self.path_coordinates.get('x'), y=self.path_coordinates.get('y') + meters)
            self.desired_coordinates['y'][0] += meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['y'] += meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            self.desired_coordinates['y'][0] += meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    def fly_right_m(self, meters):
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(x=self.path_coordinates.get('x') + meters, y=self.path_coordinates.get('y'))
            self.desired_coordinates['x'][0] += meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['x'] += meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            self.desired_coordinates['x'][0] += meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    def fly_left_m(self, meters):
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(x=self.path_coordinates.get('x') - meters, y=self.path_coordinates.get('y'))
            self.desired_coordinates['x'][0] -= meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['x'] -= meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            self.desired_coordinates['x'][0] -= meters
            while not self.check_stability(config['opt_stability_range']) and not self.stable_det:
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    def fly_to_m(self, x_meters, y_meters):
        if opt_control == 'pid':
            # self.set_opt_pid_limits('movement')
            # self.set_opt_pos_setpoints(x=self.path_coordinates.get('x') + x_meters,
            #                            y=self.path_coordinates.get('y') - y_meters)
            self.desired_coordinates['x'][0] += x_meters
            self.desired_coordinates['y'][0] -= y_meters
            while not self.check_stability(config['opt_stability_range']):
                time.sleep(0.1)
            # self.set_opt_pid_limits('stabilization')
            # self.path_coordinates['x'] += x_meters
            # self.path_coordinates['y'] -= y_meters
        elif opt_control == 'lqr':
            self.set_opt_pwm_limits(300)
            self.desired_coordinates['x'][0] += x_meters
            self.desired_coordinates['y'][0] -= y_meters
            while not self.check_stability(config['opt_stability_range']):
                time.sleep(0.1)
            self.set_opt_pwm_limits(config['lqr_max_pwm'])

    ''' 
    detection detection
    '''

    def init_detection(self, pos_pid=None, speed_pid=None):
        if det_control == 'pid':
            if pos_pid is None:
                pos_pid = default_det_pos_pid
            if speed_pid is None:
                speed_pid = default_det_speed_pid

            self.x_det_pos_pid = PID(pos_pid[0], pos_pid[1], pos_pid[2], setpoint=0)
            self.y_det_pos_pid = PID(pos_pid[0], pos_pid[1], pos_pid[2], setpoint=0)
            self.x_det_speed_pid = PID(speed_pid[0], speed_pid[1], speed_pid[2], setpoint=0)
            self.y_det_speed_pid = PID(speed_pid[0], speed_pid[1], speed_pid[2], setpoint=0)

            self.set_pid_limits(self.x_det_pos_pid, 20)
            self.set_pid_limits(self.y_det_pos_pid, 20)

            self.set_pid_limits(self.x_det_speed_pid, 30)
            self.set_pid_limits(self.y_det_speed_pid, 30)

        # create thread to send altitude
        if self.height_thread is None:
            self.height_thread = gen_thread(SimpleThread, (self.set_opt_height, 0.05))
            self.height_thread.start()

        self.shit_k = math.tan(math.radians(30))
        # start detection
        self.detect_thread.start_detection()

    def stop_detection(self):
        if self.detect_thread_ctrl is not None:
            if self.detect_thread_ctrl.is_alive():
                self.detect_thread_ctrl.stop()
        if self.detect_thread is not None:
            if self.detect_thread.is_alive():
                self.detect_thread.stop_detection()

    def pause_detection(self):
        if self.detect_thread_ctrl is not None:
            if self.detect_thread_ctrl.is_alive():
                self.detect_thread_ctrl.stop()

    def start_detection(self):
        self.detect_thread_ctrl = gen_thread(SimpleThread, (self.check_detection, 0.02))
        self.detect_thread_ctrl.start()

    def get_obj_center(self):
        return self.detect_thread.get_object()

    def check_config_change(self):
        global config, Q_opt, R_opt, K_opt, Q_det, R_det, K_det, max_pwm, max_ctrl, ki_opt, ki_det
        global yaw_output_limit, last_alt_interval
        global det_timer

        new_config = load_conf('data.json')

        if not (last_alt_interval[0] <= self.altitude <= last_alt_interval[1]):
            import control
            if 40 < self.altitude < 110 :
                last_alt_interval = [40, 110]
                Q_det = np.diag(new_config['det_configs']['[40,110]']['Q_det'])
                R_det = new_config['det_configs']['[40,110]']['R_det']
                K_det, _, _ = control.lqr(A_det, B_det, Q_det, R_det)
                max_ctrl = new_config['det_configs']['[40,110]']['lqr_max_ctrl']
            elif 0 < self.altitude <= 40:
                last_alt_interval = [0, 40]
                Q_det = np.diag(new_config['det_configs']['[0,40]']['Q_det'])
                R_det = new_config['det_configs']['[0,40]']['R_det']
                K_det, _, _ = control.lqr(A_det, B_det, Q_det, R_det)
                max_ctrl = new_config['det_configs']['[0,40]']['lqr_max_ctrl']

        if config != new_config:
            if config['opt_pos_pid'] != new_config['opt_pos_pid']:
                self.x_pos_pid.tunings = new_config['opt_pos_pid']
                self.y_pos_pid.tunings = new_config['opt_pos_pid']
            if config['opt_speed_pid'] != new_config['opt_speed_pid']:
                self.x_speed_pid.tunings = new_config['opt_speed_pid']
                self.y_speed_pid.tunings = new_config['opt_speed_pid']
            if config['det_pos_pid'] != new_config['det_pos_pid']:
                self.x_det_pos_pid.tunings = new_config['det_pos_pid']
                self.y_det_pos_pid.tunings = new_config['det_pos_pid']
            if config['det_speed_pid'] != new_config['det_speed_pid']:
                self.x_det_speed_pid.tunings = new_config['det_speed_pid']
                self.y_det_speed_pid.tunings = new_config['det_speed_pid']
            if config['heading_pid'] != new_config['heading_pid']:
                self.yaw_pid.tunings = new_config['heading_pid']
            # if config['opt_pid_limit'] != new_config['opt_pid_limit']:
            #     opt_output_limits = {'stabilization': new_config['opt_pid_limit'][0],
            #                          'movement': new_config['opt_pid_limit'][1]}
            # if config['det_pid_limit'] != new_config['det_pid_limit']:
            #     det_output_limit = new_config['det_pid_limit']
            #     self.x_pid_det.output_limits = (-det_output_limit, det_output_limit)
            #     self.y_pid_det.output_limits = (-det_output_limit, det_output_limit)
            if config['yaw_pid_limit'] != new_config['yaw_pid_limit']:
                yaw_output_limit = new_config['yaw_pid_limit']
                self.yaw_pid.output_limits = (-yaw_output_limit, yaw_output_limit)
            if config['mass'] != new_config['mass'] or config['Q_opt'] != new_config['Q_opt'] or config['R_opt'] != \
                    new_config['R_opt']:
                import control
                Q_opt = np.diag(new_config['Q_opt'])
                R_opt = new_config['R_opt']
                K_opt, _, _ = control.lqr(A_opt, B_opt, Q_opt, R_opt)
            if config['mass'] != new_config['mass'] or config['Q_det'] != new_config['Q_det'] or config['R_det'] != \
                    new_config['R_det']:
                import control
                Q_det = np.diag(new_config['Q_det'])
                R_det = new_config['R_det']
                K_det, _, _ = control.lqr(A_det, B_det, Q_det, R_det)

            if config['lqr_max_pwm'] != new_config['lqr_max_pwm']:
                max_pwm = new_config['lqr_max_pwm']
            if config['lqr_max_ctrl'] != new_config['lqr_max_ctrl']:
                max_ctrl = new_config['lqr_max_ctrl']
            if config['ki_opt'] != new_config['ki_opt']:
                ki_opt = new_config['ki_opt']
            if config['ki_det'] != new_config['ki_det']:
                ki_det = new_config['ki_det']
            config = new_config.copy()

    def check_detection(self):
        global last_vector, i_term_x_det, i_term_y_det, fix_timer, sp, opt_control, speeds_vect
        self.check_config_change()

        last_norm_vector = self.norm_vector
        vector, self.norm_vector = self.detect_thread.get_vectors()

        if vector is not None and self.norm_vector is not None:
            if self.optflow_thread.optflow:
                if self.opt_ctrl_thread:
                    if self.opt_ctrl_thread.is_alive():
                        if not fix_timer:
                            fix_timer = 1
                            opt_control = 'lqr'

                        if fix_timer == 1:
                            movements = self.optflow_thread.get_local_movement()
                            self.set_opt_pos_setpoints(x=movements[0]-(self.norm_vector[0]), y=movements[1]-(self.norm_vector[1]))
                            print('pos is', movements)
                            print('vect is', self.norm_vector)
                            print(f'sp is {movements[0]-self.norm_vector[0]},{movements[1]-self.norm_vector[1]}')

                        if fix_timer == 2:                                                      
                            self.pause_optflow()
            if last_vector:
                if last_vector != vector:
                    speed = self.detect_thread.get_detection_speed()
                    speed_abs = np.sqrt(speed[0]**2+speed[1]**2)
                    speeds_vect.append(speed_abs)
                    if len(speeds_vect) > 10:
                        speeds_vect.pop(0)
                    print('mean speed', np.mean(speeds_vect))
                    if fix_timer == 2 or (np.mean(speeds_vect) < 5 and self.check_stability(config['opt_stability_range'])) or not self.optflow_thread.optflow:
                        movements = self.optflow_thread.get_local_movement()

                        self.set_opt_pos_setpoints(x=movements[0] - (self.norm_vector[0] ),
                                                   y=movements[1] - (self.norm_vector[1] ))

                        fix_timer = 2
                        vx, vy = self.detect_thread.get_detection_speed()

                        ctrl_x = ctrl_y = 0

                        self.stable_det = abs(self.norm_vector[0]) < config['det_stability_range'] and \
                                  abs(self.norm_vector[1]) < config['det_stability_range']

                        if self.stable_det:
                            self.stable_det_ctr += 1
                        else:
                            self.stable_det_ctr = 0

                        if det_control == 'pid':
                            pos_error_x = round(self.norm_vector[0], 2)
                            pos_error_y = round(self.norm_vector[1], 2)
                            print('pos_error_x', pos_error_x, 'pos_error_y', pos_error_y)

                            speed_sp_x = round(self.x_det_pos_pid(pos_error_x), 2)
                            speed_sp_y = round(self.y_det_pos_pid(pos_error_y), 2)
                            print('speed_sp_x', speed_sp_x, 'speed_sp_y', speed_sp_y)
                            print('speed_x', round(vx, 2), 'speed_y', round(vy, 2))

                            speed_error_x = - round(speed_sp_x - vx, 2)
                            speed_error_y = - round(speed_sp_y - vy, 2)
                            print('speed_error_x', speed_error_x, 'speed_error_y', speed_error_y)

                            ctrl_x = int(self.x_det_speed_pid(speed_error_x) * 300 / 30)
                            ctrl_y = int(self.y_det_speed_pid(speed_error_y) * 300 / 30)

                        elif det_control == 'lqr':
                            x_st = np.array([self.norm_vector[0], vx])
                            y_st = np.array([self.norm_vector[1], vy])

                            if abs(self.norm_vector[0]) < 10 and abs(
                                    self.norm_vector[1]) < 10:
                                i_term_x_det -= ki_det * (self.norm_vector[0])
                                i_term_y_det -= ki_det * (self.norm_vector[1])
                            if ki_det == 0:
                                i_term_x_det = i_term_y_det = 0
                            # print('x_st', x_st)
                            # print('y_st', y_st)
                            ctrl_x = map_custom_to_pwm(-np.dot(K_det, x_st), max_ctrl, max_pwm)
                            ctrl_y = map_custom_to_pwm(-np.dot(K_det, y_st), max_ctrl, max_pwm)

                            # if self.shit_k * vector[0] > vector[1] > - self.shit_k * vector[0]:
                            #     ctrl_y = 0
                            # if self.shit_k * vector[0] < vector[1] < - self.shit_k * vector[0]:
                            #     ctrl_y = 0

                        if abs(ctrl_x - self.ctrl_x) > max_ctrl_change_rate or abs(
                                ctrl_y - self.ctrl_y) > max_ctrl_change_rate:
                            print('ctrl_x', ctrl_x, 'ctrl_last', self.ctrl_x)
                            print('ctrl_y', ctrl_y, 'ctrl_last', self.ctrl_y)
                            print("Slow change")

                        if ctrl_x - self.ctrl_x > max_ctrl_change_rate:
                            self.ctrl_x += max_ctrl_change_rate
                        elif ctrl_x - self.ctrl_x < -max_ctrl_change_rate:
                            self.ctrl_x -= max_ctrl_change_rate
                        else:
                            self.ctrl_x = ctrl_x

                        if ctrl_y - self.ctrl_y > max_ctrl_change_rate:
                            self.ctrl_y += max_ctrl_change_rate
                        elif ctrl_y - self.ctrl_y < -max_ctrl_change_rate:
                            self.ctrl_y -= max_ctrl_change_rate
                        else:
                            self.ctrl_y = ctrl_y

                        self.com.serial_w(
                            ctrl(roll=clip(self.ctrl_x + i_term_x_det),
                                    pitch=clip(self.ctrl_y + i_term_y_det), yaw=self.yaw_output, throttle=self.throttle))
            else:
                last_vector = vector


        else:
            ctrl(roll=0, pitch=0, yaw=0, throttle=self.throttle)
            # if self.norm_vector is not None:
                
        # else:
        #     if self.opt_ctrl_thread:
        #         if not self.opt_ctrl_thread.is_alive():
                    
        #             self.resume_optflow()
        #else:
            #if self.throttle:
                #self.com.serial_w(ctrl(throttle=self.throttle))
