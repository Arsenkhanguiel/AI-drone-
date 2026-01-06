import math
import threading
import time
import traceback
import cv2
import numpy as np
from DetectionStateMachine import DetectionStateMachine
# from distance_measurement import assign_params, find_meters
from kalman_filter import KalmanFilter
from log import logger
from lowPass import lowPassFilter
from smoothTransition import SmoothTransition
from multiprocessing import Process, Queue, Pipe, Manager, Lock, Event
import queue
from FlaskSt_io_http import FlaskStreamer
from ultralytics import YOLO
from filterpy.kalman import KalmanFilter as KF
# from video_writer import get_writers

data = np.load("MultiMatrix_cam4.npz")

camMatrix = data["camMatrix"]
distCoef = data["distCoef"]

frame_size = (640, 480)
roi = (150, 120, 340, 240)
######################################
detector = cv2.ORB_create()
############################################################
# detector = cv2.FastFeatureDetector_create(threshold=10, nonmaxSuppression=True, type=cv2.FastFeatureDetector_TYPE_9_16)
# brief = cv2.xfeatures2d.BriefDescriptorExtractor_create()

matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

feature_mask = np.zeros(frame_size, dtype=np.uint8)
x, y, w, h = roi
feature_mask[y:y + h, x:x + w] = 255

mask = None
vertical_movement = []
horizontal_movement = []
desc0, p0 = None, None

# tracker = cv2.legacy.TrackerTLD_create()
track = False
ctr = 0
frame_count = 0

angle=0
def enhance(frame, b1, b2, b3):
    if not b1:
        return frame

    # Load image
    image = frame

    # Convert the image from BGR to YCrCb color space
    ycrcb_image = cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb)

    # Split the image into Y, Cr, and Cb channels
    y_channel, cr_channel, cb_channel = cv2.split(ycrcb_image)
    y_channel_ = y_channel.copy()

    if b2:
        # Perform contrast stretching on the Y channel
        y_channel_ = cv2.normalize(y_channel_, None, 0, 255, cv2.NORM_MINMAX)

    if b3:
        # Perform histogram equalization on the stretched Y channel
        y_channel_ = cv2.equalizeHist(y_channel_)

    # Merge the enhanced Y channel back with Cr and Cb channels
    enhanced_ycrcb_image = cv2.merge([y_channel_, cr_channel, cb_channel])

    # Convert the image back from YCrCb to BGR color space
    enhanced_image = cv2.cvtColor(enhanced_ycrcb_image, cv2.COLOR_YCrCb2BGR)

    return enhanced_image


def check_dup(original, duplicate):
    difference = cv2.subtract(original, duplicate)
    b, g, r = cv2.split(difference)
    return cv2.countNonZero(b) == 0 and cv2.countNonZero(g) == 0 and cv2.countNonZero(r) == 0


def euclid(p1, p2):
    return np.sqrt(np.square(p1[0] - p2[0]) + np.square(p1[1] - p2[1]))


def check_point(p, size):
    out_of_bounds = False
    if p[0][0] < 20 or p[0][1] < 20:
        out_of_bounds = True
    if p[0][0] > (size[0] - 20) or p[0][1] > (size[1] - 20):
        out_of_bounds = True
    return out_of_bounds


def max_dist(list1, list2):
    euclids = []
    for i in list2:
        euclid_sum = 0
        for j in list1:
            euclid_sum += euclid((i[0][0], i[0][1]), (j[0][0], j[0][1]))
        euclids.append(euclid_sum)
    tmp_euclids = euclids.copy()
    tmp_euclids.sort(reverse=True)
    return list2[euclids.index(tmp_euclids[0])]


def min_dist(size, det_centers):
    center = size[0] / 2, size[1] / 2
    euclids = []
    # euclid_sum = 0
    for det in det_centers:
        euclids.append(euclid(center, det))

    tmp_euclids = euclids.copy()
    tmp_euclids.sort(reverse=False)
    return det_centers[euclids.index(tmp_euclids[0])]


def angle_between_vectors(v1, v2):
    angle_rad = np.arctan2(v2[1], v2[0]) - np.arctan2(v1[1], v1[0])
    angle_deg = np.degrees(angle_rad)
    return angle_rad, angle_deg


def copy_st(list1, list2, st):
    tmp_list = []
    flag = False
    for i in range(len(st)):
        if st[i] == 1:
            tmp_list.append(list1[i])
        else:
            while True:
                el = list2[np.random.randint(0, len(list2))]
                for i in range(len(tmp_list)):
                    if (el == tmp_list[i]).all():
                        flag = True
                        break
                if flag:
                    flag = 0
                    continue
                tmp_list.append(el)
                break
    return tmp_list


def filter_tracks(tracks):
    avg_track = 0
    if len(tracks):
        for track in tracks:
            avg_track += track[1]
        avg_track /= len(tracks)
        # print('avg',avg_track)

        deviations = []
        for track in tracks:
            deviations.append(abs(track[1] - avg_track))

        # print(deviations)
        sorted_indices = np.argsort(deviations)
        # print(sorted_indices)
        num_points_to_keep = int(len(sorted_indices) * (85 / 100))
        # print(num_points_to_keep)

        kept_indices = sorted_indices[:num_points_to_keep]
        # print(kept_indices)

        # print(tracks.shape)
        new_tracks = tracks[kept_indices]
        # print(new_tracks.shape)
    else:
        return tracks
    return new_tracks


lk_params = dict(winSize=(15, 15),
                 maxLevel=5,
                 criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03))

max_corners = 5
feature_params = dict(maxCorners=max_corners,
                      qualityLevel=0.05,
                      minDistance=45,
                      blockSize=7)

colors = np.random.randint(0, 255, (100, 3))
MAX_KEYPOINTS = 100
#raw_data = open(f'raw_pos{time.time()}.csv', 'w')


def gstreamer_pipeline(
        capture_width=1280,
        capture_height=960,
        display_width=640,
        display_height=480,
        framerate=30,
        flip_method=0,
):
    return (
            "nvarguscamerasrc ! "
            "video/x-raw(memory:NVMM), "
            "width=(int)%d, height=(int)%d, "
            "format=(string)NV12, framerate=(fraction)%d/1 ! "
            "nvvidconv flip-method=%d ! "
            "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
            "videoconvert ! "
            "video/x-raw, format=(string)BGR ! appsink"
            % (
                capture_width,
                capture_height,
                framerate,
                flip_method,
                display_width,
                display_height,
            )
    )


def init_cam():
    cap = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)
    # cap = cv2.VideoCapture(1)
    # cap.set(cv2.CAP_PROP_FPS, 15)
    # cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    # cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    # cap.set(cv2.CAP_PROP_FPS, 30)

    while True:
        ret, frame = cap.read()
        if ret:
            print('frame ok')
            break

    return cap, frame.shape


def sharpen_image(image):
    # Create a sharpening kernel
    kernel = np.array([[-1, -1, -1], [-1, 9, -1], [-1, -1, -1]])

    # Apply the kernel to the image
    sharpened_image = cv2.filter2D(image, -1, kernel)

    return sharpened_image


def draw_the_cross(image, size):
    center_x = size[0] // 2
    center_y = size[1] // 2
    cross_length = 10
    cross_color = (0, 0, 255)
    cv2.line(image, (center_x - cross_length, center_y), (center_x + cross_length, center_y), cross_color, 2)
    cv2.line(image, (center_x, center_y - cross_length), (center_x, center_y + cross_length), cross_color, 2)


def draw_boxes(image, size, det, pred):
    center = size[0] // 2, size[1] // 2
    cv2.line(image, (int(det[0]) - 15, int(det[1])),
             (int(det[0]) + 15, int(det[1])), (0, 255, 0), 2)
    cv2.line(image, (int(det[0]), int(det[1]) - 15),
             (int(det[0]), int(det[1]) + 15), (0, 255, 0), 2)
    cv2.rectangle(image, (int(pred[0]) - 10, int(pred[1]) - 10), (int(pred[0]) + 10, int(pred[1]) + 10),
                  (0, 255, 0), 2)
    cv2.arrowedLine(image, center, (int(pred[0]), int(pred[1])),
                    (0, 0, 255), 3)
    return image


def write_frame_text(image, alt, opt_dist_loc, opt_dist_glob, ctrls, det_dist, stable_det,
                     opt_control, det_control, det_state, opt_pid=None, det_pid=None, q=None, r=None):
    global frame_count
    font = cv2.FONT_HERSHEY_SIMPLEX
    color = (0, 0, 200)
    frame_count += 1
    # alt
    cv2.putText(image, f'ALT:{round(alt, 2)}', (35, 425), font, 0.7, color, 2, 2)
    cv2.putText(image, f'frame {frame_count}', (35, 445), font, 0.7, color, 2, 2)
    # with open('mov.csv', 'a') as f:
    #     f.write(f'{frame_count},{opt_dist_loc[0]},{opt_dist_loc[1]},{opt_pid}\n')

    label = f'State: {det_state}'
    cv2.putText(image, label, (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    # det_dist
    if det_dist is not None:
        cv2.putText(image, f'DET: X:{round(float(det_dist[0]), 2)} Y:{round(float(det_dist[1]), 2)}', (400, 35), font,
                    0.6, color, 2,
                    2)
    else:
        cv2.putText(image, 'DET: No detected object', (400, 35), font, 0.6, color, 2, 2)

    # opt_dist
    if opt_dist_loc:
        cv2.putText(image, 'OPT local: X:%.2f Y:%.2f' % (opt_dist_loc[0], opt_dist_loc[1]), (380, 60), font, 0.5, color,
                    2,
                    2)
        cv2.putText(image, 'OPT global: X:%.2f Y:%.2f' % (opt_dist_glob[0], opt_dist_glob[1]), (380, 85), font, 0.5,
                    color, 2,
                    2)
    else:
        cv2.putText(image, 'OPT local: X:0.00 Y:0.00', (380, 60), font, 0.6, color, 2, 2)
        cv2.putText(image, 'OPT global: X:0.00 Y:0.00', (380, 85), font, 0.6, color, 2, 2)

    if ctrls:
        x = int(abs(ctrls[0]) // 100)
        if ctrls[0] < 0:
            x = '<' * x
        elif ctrls[0] > 0:
            x = '>' * x
        else:
            x = '---'

        y = int(abs(ctrls[1]) // 100)
        if ctrls[1] < 0:
            y = '^' * y
        elif ctrls[1] > 0:
            y = 'v' * y
        else:
            y = '---'

        cv2.putText(image, f'roll{x}, pitch{y}', (400, 110), font, 0.6, color, 2, 2)
    else:
        cv2.putText(image, f'{ctrls}', (400, 110), font, 0.6, color, 2, 2)

    if det_control == opt_control == 'pid':
        cv2.putText(image, f'DET PID: {det_pid}', (400, 135), font, 0.6, color, 2, 2)
        cv2.putText(image, f'OPT PID: {opt_pid}', (400, 160), font, 0.6, color, 2, 2)
    elif det_control == 'pid':
        cv2.putText(image, f'DET PID: {det_pid}', (400, 135), font, 0.6, color, 2, 2)
        cv2.putText(image, f'LQR Q:{q[0][0]}/{q[1][1]}, R:{r}', (400, 160), font, 0.6, color, 2, 2)
    elif opt_control == 'pid':
        cv2.putText(image, f'OPT PID: {opt_pid}', (400, 135), font, 0.6, color, 2, 2)
        cv2.putText(image, f'LQR Q:{q[0][0]}/{q[1][1]}, R:{r}', (400, 160), font, 0.6, color, 2, 2)
    else:
        cv2.putText(image, f'LQR Q:{q[0][0]}/{q[1][1]}, R:{r}', (400, 135), font, 0.6, color, 2, 2)

    if stable_det:
        cv2.putText(image, f'Stable detection:{stable_det}', (400, 180), font, 0.6, (0, 255, 0), 2, 2)
    else:
        cv2.putText(image, f'Stable detection:{stable_det}', (400, 180), font, 0.6, color, 2, 2)


def local_to_global(x, y, alpha):
    glob_x = x * math.cos(math.radians(alpha)) - y * math.sin(math.radians(alpha))
    glob_y = x * math.sin(math.radians(alpha)) + y * math.cos(math.radians(alpha))
    return glob_x, glob_y


def global_to_local(x, y, alpha):
    alpha_rad = np.deg2rad(alpha)
    d = np.array([x, y])
    R_inverse = np.array([[np.cos(-alpha_rad), -np.sin(-alpha_rad)],
                          [np.sin(-alpha_rad), np.cos(-alpha_rad)]])
    v_transformed = R_inverse.dot(d)
    return v_transformed[0], v_transformed[1]


def filter_closest_points_desc(points, descriptors, centroid, num_points=MAX_KEYPOINTS):
    # find points distances
    distances = np.sqrt(((points - centroid) ** 2).sum(axis=2))

    # sort indices
    sorted_indices = np.argsort(distances, axis=0)

    # get closest
    closest_points = points[sorted_indices[:num_points].flatten()]
    closest_descriptors = descriptors[sorted_indices[:num_points].flatten()]

    return closest_points, closest_descriptors


def draw_roi(frame, roi):
    x, y, w, h = roi
    cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)


def draw_features(frame, points, color=(0, 255, 0)):
    for point in points[:, 0]:
        cv2.circle(frame, (int(point[0]), int(point[1])), 3, color, -1)


class CameraThread(threading.Thread):
    def __init__(self, k_hor, k_vert,telemetry):
        super().__init__()
        self.initialized = False
        self.last_pred = None
        self.cap, self.size = init_cam()

        self.detected_object = None
        self._stop_event = threading.Event()

        self.init_optflow = False
        self.detection = False
        self.optflow = False
        self.frame_flask = Queue(maxsize=1)
        self.telemetry=telemetry
        self.height = 0
        self.k_hor = k_hor
        self.k_vert = k_vert
        self.global_movement = [0, 0]
        self.local_movement = [0, 0]
        self.movement_change = [0, 0]
        self.x_movement = 0
        self.y_movement = 0
        self.size = self.size[1], self.size[0]

        self.vector = None
        self.norm_vector = None
        self.norm_vector_change = [0, 0]
        self.local_norm_vector = None
        self.last_speeds = [0, 0]
        self.accel = 0
        # self.rotation = 0.0

        self.alt = 0
        self.det_dist = ()
        self.det_pid = []
        self.opt_pid = []
        self.ctrls = None
        self.stable_det = False
        self.alpha = 0
        self.q = None
        self.r = None
        self.det_control = ''
        self.opt_control = ''

        self.frames = {'det': None, 'opt': None}
        self.old_frames = {'det': None, 'opt': None}

        self.model = None
        self.angle_queue = []
        self.opt_smooth = [SmoothTransition(), SmoothTransition()]
        self.det_smooth = [SmoothTransition(), SmoothTransition()]

        self.state_machine = DetectionStateMachine()
        self.prev_gray = None
        self.pyramid_levels = 2
        self.pyramid_scale = 0.5
        self.flow_counter = 0
        self.detect_counter = 0
        self.last_detection = None
        self.prev_angle = 0.0  
        self.smoothing_alpha = 0.3
        self.init_kalman()

    def set_text_values(self, alt, ctrls, det_dist, stable_det, opt_pid, det_pid, q, r, opt_control, det_control):
        self.alt = alt
        self.det_dist = det_dist
        self.det_pid = det_pid
        self.opt_pid = opt_pid
        self.ctrls = ctrls
        self.stable_det = stable_det
        self.q = q
        self.r = r
        self.opt_control = opt_control
        self.det_control = det_control

    def init_optical_flow(self):
        self.init_optflow = True

    def start_optflow(self):
        self.optflow = True

    def stop_optflow(self):
        self.optflow = False

    def start_detection(self):
        self.detection = True

    def stop_detection(self):
        self.detection = False

    def stop(self):
        self._stop_event.set()

    def get_object(self):
        return self.detected_object

    def get_vectors(self):
        v1 = self.det_smooth[0].get_value()
        v2 = self.det_smooth[1].get_value()
        if v1 is None or v2 is None or self.detected_object is None:
            vect = None
        else:
            vect = v1, v2
        return self.vector, vect

    def get_detection_speed(self):
        return self.det_smooth[0].change_speed, self.det_smooth[1].change_speed

    def get_local_movement(self):
        return self.opt_smooth[0].get_value(), self.opt_smooth[1].get_value()
        # return self.x_movement, self.y_movement

    def get_local_speed(self):
        return self.opt_smooth[0].change_speed, self.opt_smooth[1].change_speed
        # return self.x_movement, self.y_movement

    def get_global_movement(self):
        return self.global_movement[0], self.global_movement[1]

    def set_height(self, new_height):
        self.height = new_height

    def set_angle(self, angle):
        # self.angle_queue.append(angle)
        # if len(self.angle_queue) > 5:
        #     self.angle_queue.pop(0)
        # self.alpha = sum(self.angle_queue)/len(self.angle_queue)
        self.alpha = angle

    def clear_movements(self):
        self.global_movement = [0, 0]

    def find_vector(self, det_center):
        frame_center = 0.5 * self.size[0], 0.5 * self.size[1]
        if det_center is not None:
            vector = (det_center[0] - frame_center[0]), (det_center[1] - frame_center[1])
            norm_vector = list((-vector[0] * self.height * self.k_hor, -vector[1] * self.height * self.k_vert))
            logger.info(
                f'Found object {det_center}, pixel vector is {vector}, normalized vector is '
                f'{norm_vector}, altitude:{self.height}')
        else:
            vector = None
            norm_vector = None
        return vector, norm_vector
    def init_kalman(self):
        """Инициализация фильтра Калмана для сглаживания угла"""
        self.kf = KF(dim_x=2, dim_z=1)
        self.kf.x = np.array([0., 0.])  # Угол и угловая скорость
        self.kf.F = np.array([[1, 0.1], [0, 1]])  # Матрица перехода (dt=0.1)
        self.kf.H = np.array([[1, 0]])  # Матрица наблюдения
        self.kf.P *= 1e-2  # Ковариация
        self.kf.R = 0.1  # Шум измерений
        self.kf.Q = np.eye(2) * 0.01  # Шум процесса

    def preprocess_frame(self, frame):
        """Предобработка кадра для подавления шума"""
        if frame is None or len(frame.shape) != 2:
            raise ValueError("Кадр должен быть одноканальным изображением")
        frame = cv2.GaussianBlur(frame, (5, 5), 0)
        return frame
    def filter_closest_points_desc(self, points, desc, center, num_points):
        """Фильтрация точек по расстоянию от центра"""
        distances = [np.linalg.norm(p[0] - center) for p in points]
        indices = np.argsort(distances)[:num_points]
        return points[indices], desc[indices] if desc is not None else None

    def feature_flow(self, frame, filters,opt_kf, feature_mask=None):
        global desc0, p0, angle
        start_time = time.time()
        frame = frame.copy()

        # Downsample frame for faster processing
        scale_factor = 0.5
        gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray_frame = self.preprocess_frame(gray_frame)  # Предобработка для подавления шума

        # Проверка качества изображения
        if np.mean(gray_frame) < 50 or np.std(gray_frame) < 20:
            logger.warning("Низкая яркость или контрастность изображения")
            return self.alpha

        # Dense optical flow (every 5th frame)
        flow_x = flow_y = 0
        self.flow_counter += 1
        if self.prev_gray is not None and self.flow_counter % 5 == 0:
            flow_start = time.time()
            try:
                if cv2.cuda.getCudaEnabledDeviceCount() > 0:
                    prev_gpu = cv2.cuda_GpuMat()
                    curr_gpu = cv2.cuda_GpuMat()
                    prev_gpu.upload(self.prev_gray)
                    curr_gpu.upload(gray_frame)
                    flow_gpu = cv2.cuda_FarnebackOpticalFlow.create(
                        numLevels=self.pyramid_levels, pyrScale=self.pyramid_scale, winSize=10, numIters=2)
                    flow = flow_gpu.calc(prev_gpu, curr_gpu, None).download()
                else:
                    flow = cv2.calcOpticalFlowFarneback(self.prev_gray, gray_frame, None,
                                                        pyr_scale=self.pyramid_scale,
                                                        levels=self.pyramid_levels,
                                                        winsize=10,
                                                        iterations=2,
                                                        poly_n=5,
                                                        poly_sigma=1.1,
                                                        flags=0)
                flow_x = np.median(flow[..., 0]) / scale_factor
                flow_y = np.median(flow[..., 1]) / scale_factor
            except Exception as e:
                logger.warning(f"Dense flow failed: {e}")
            logger.info(f"Dense flow time: {time.time() - flow_start:.3f}s")

        self.prev_gray = gray_frame.copy()

        # Sparse optical flow with ORB
        orb_start = time.time()
        kp1, desc1 = detector.detectAndCompute(gray_frame, feature_mask)  # Исправлено: gray_frame
        p1 = np.array([kp.pt for kp in kp1], dtype=np.float32).reshape(-1, 1, 2) if kp1 else np.array([]).reshape(-1, 1, 2)

        num_features = min(MAX_KEYPOINTS, len(p1))
        if num_features > 0:
            p1, desc1 = self.filter_closest_points_desc(p1, desc1, (self.size[0] / 2, self.size[1] / 2), num_points=num_features)
        logger.info(f"ORB time: {time.time() - orb_start:.3f}s")

        if desc1 is not None and len(desc1) < 2:
            desc1 = None

        match_start = time.time()
        good_matches = []
        if desc0 is not None and desc1 is not None:
            matches = matcher.match(desc0, desc1)
            # Ratio test для повышения точности
            good_matches = []
            for i, m in enumerate(matches):
                if i < len(matches) - 1 and m.distance < 0.7 * matches[i + 1].distance:
                    good_matches.append(m)
            good_matches = sorted(good_matches, key=lambda x: x.distance)[:num_features]
        else:
            logger.warning('No features found')
        logger.info(f"Matching time: {time.time() - match_start:.3f}s")

        shifts = []
        for match in good_matches:
            pt1 = p0[match.queryIdx][0]
            pt2 = p1[match.trainIdx][0]
            shift = (pt2[0] - pt1[0], pt2[1] - pt1[1])
            shifts.append(shift)

        pts1 = np.float32([p0[m.queryIdx] for m in good_matches])
        pts2 = np.float32([p1[m.trainIdx] for m in good_matches])

        # Simplified homography
        homo_start = time.time()
        dx = dy = 0
        if len(pts1) > 5 and len(pts2) > 5:
            M, mask = cv2.estimateAffine2D(pts1, pts2, ransacReprojThreshold=1.5)  # Строгий RANSAC

            if M is not None and np.sum(mask) > len(good_matches) * 0.6:  # Проверка качества
                raw_angle = np.arctan2(M[1, 0], M[0, 0]) * 180 / np.pi
                self.kf.predict()
                self.kf.update(raw_angle)
                angle = self.kf.x[0]
                # angle = filters[0].update(raw_angle) if filters[0] else raw_angle
                # angle = raw_angle


                # if not opt_kf.inited:
                #     opt_kf.set_init_state(*raw_angle)
                #     angle = list(opt_kf.correct(*raw_angle))
            else:
                angle = self.alpha
                logger.warning("Недостаточно inliers для аффинного преобразования")

            # Создание матрицы поворота, как указано
         
            matches_mask = mask.ravel().tolist()
            filtered_shifts = [shifts[i] for i in range(len(shifts)) if matches_mask[i]]
            if len(filtered_shifts) > 0:
                x = [s[0] for s in filtered_shifts]
                y = [s[1] for s in filtered_shifts]
                dx = (np.median(x) + flow_x) / 2 if x else flow_x
                dy = (np.median(y) + flow_y) / 2 if y else flow_y
                speed_x = dx / 0.1
                speed_y = dy / 0.1
                self.accel = [(speed_x - self.last_speeds[0]) / 0.1, (speed_y - self.last_speeds[1]) / 0.1]
                self.last_speeds = [speed_x, speed_y]
                logger.info(f"Angle: {angle:.2f} degrees, inliers: {np.sum(mask)}/{len(good_matches)}")
            else:
                dx = flow_x
                dy = flow_y
                self.last_speeds = [0, 0]
                self.accel = [0, 0]
        else:
            dx = flow_x
            dy = flow_y
            speed_x = dx / 0.1
            speed_y = dy / 0.1
            self.accel = [(speed_x - self.last_speeds[0]) / 0.1, (speed_y - self.last_speeds[1]) / 0.1]
            self.last_speeds = [speed_x, speed_y]
            angle = self.alpha
        logger.info(f"Homography time: {time.time() - homo_start:.3f}s")

        glob_x, glob_y = local_to_global(dx, dy, self.alpha)
        glob_x_filtered = filters[0].update(glob_x) if filters[0] else glob_x
        glob_y_filtered = filters[1].update(glob_y) if filters[1] else glob_y

        x_mov = glob_x_filtered * self.height * self.k_hor
        y_mov = glob_y_filtered * self.height * self.k_vert

        self.global_movement[0] -= x_mov
        self.global_movement[1] -= y_mov
        # with open('raw_data.txt', 'a') as f:  # Предполагаемый raw_data
        #     f.write(f'{dx},{dy},{self.alpha},{glob_x},{glob_y},{self.height},{-x_mov},{-y_mov}\n')

        new_local_movement = global_to_local(self.global_movement[0], self.global_movement[1], self.alpha)
        self.local_movement = new_local_movement
        self.x_movement = self.local_movement[0]
        self.y_movement = self.local_movement[1]

        if self.opt_smooth[0] and self.opt_smooth[1]:
            self.opt_smooth[0].update_value(self.x_movement)
            self.opt_smooth[1].update_value(self.y_movement)

        draw_features(frame, p1)
        M = cv2.getRotationMatrix2D((self.size[0] / 2, self.size[1] / 2), angle, 1)
        frame_rotated = cv2.warpAffine(frame, M, (self.size[0], self.size[1]))
        self.frames['opt'] = frame_rotated
        p0, desc0 = p1, desc1
        self.alpha = angle  # Обновляем ориентацию
        logger.info(f"Feature flow total time: {time.time() - start_time:.3f}s")
        # return angle

    # def feature_flow(self, frame, filters):
        # global desc0, p0,angle
        # start_time = time.time()
        # frame = frame.copy()
    
        # # Downsample frame for faster processing
        # scale_factor = 0.5
        # ########################################################
        # # small_frame = cv2.resize(frame, (0, 0), fx=scale_factor, fy=scale_factor)
        # ###################################################################
        # gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # # Dense optical flow (every 5th frame)
        # flow_x = flow_y = 0
        # self.flow_counter += 1
        # if self.prev_gray is not None and self.flow_counter % 5 == 0:
        #     flow_start = time.time()
        #     try:
        #         if cv2.cuda.getCudaEnabledDeviceCount() > 0:
        #             prev_gpu = cv2.cuda_GpuMat()
        #             curr_gpu = cv2.cuda_GpuMat()
        #             prev_gpu.upload(self.prev_gray)
        #             curr_gpu.upload(gray_frame)
        #             flow_gpu = cv2.cuda_FarnebackOpticalFlow.create(
        #                 numLevels=self.pyramid_levels, pyrScale=self.pyramid_scale, winSize=10, numIters=2)
        #             flow = flow_gpu.calc(prev_gpu, curr_gpu, None).download()
        #         else:
        #             flow = cv2.calcOpticalFlowFarneback(self.prev_gray, gray_frame, None, 
        #                                                 pyr_scale=self.pyramid_scale, 
        #                                                 levels=self.pyramid_levels, 
        #                                                 winsize=10,
        #                                                 iterations=2,
        #                                                 poly_n=5,
        #                                                 poly_sigma=1.1,
        #                                                 flags=0)
        #         flow_x = np.median(flow[..., 0]) / scale_factor
        #         flow_y = np.median(flow[..., 1]) / scale_factor
        #     except Exception as e:
        #         logger.warning(f"Dense flow failed: {e}")
        #     logger.info(f"Dense flow time: {time.time() - flow_start:.3f}s")

        # self.prev_gray = gray_frame.copy()

        # # Sparse optical flow with ORB
        # orb_start = time.time()
        # ###############################################
        # kp1, desc1 = detector.detectAndCompute(frame, feature_mask)
        # ###############################################
        # # kp1 = detector.detect(frame, feature_mask)
        # # kp1, desc1 = brief.compute(frame, kp1)


        # p1 = np.array([kp.pt for kp in kp1], dtype=np.float32).reshape(-1, 1, 2) if kp1 else np.array([]).reshape(-1, 1, 2)
        
        # num_features = min(MAX_KEYPOINTS, len(p1))
        # if num_features > 0:
        #     p1, desc1 = filter_closest_points_desc(p1, desc1, (self.size[0] / 2, self.size[1] / 2), num_points=num_features)
        # logger.info(f"ORB time: {time.time() - orb_start:.3f}s")

        # if desc1 is not None and len(desc1) < 2:
        #     desc1 = None

        # match_start = time.time()
        # good_matches = []
        # if desc0 is not None and desc1 is not None:
        #     matches = matcher.match(desc0, desc1)
        #     good_matches = sorted(matches, key=lambda x: x.distance)[:num_features]
        # else:
        #     logger.warning('No features found')
        # logger.info(f"Matching time: {time.time() - match_start:.3f}s")

        # shifts = []
        # for match in good_matches:
        #     pt1 = p0[match.queryIdx][0]
        #     pt2 = p1[match.trainIdx][0]
        #     shift = (pt2[0] - pt1[0], pt2[1] - pt1[1])
        #     shifts.append(shift)

        # pts1 = np.float32([p0[m.queryIdx] for m in good_matches])
        # pts2 = np.float32([p1[m.trainIdx] for m in good_matches])

        # # Simplified homography
        # homo_start = time.time()
        # dx = dy = 0
        # if len(pts1) > 5 and len(pts2) > 5:
        #     M, mask = cv2.estimateAffine2D(pts1, pts2, ransacReprojThreshold=3)

        #     # angle = 0.0
        #     if M is not None and np.sum(mask) > len(good_matches) * 0.5:  # Проверка качества
        #         angle = np.arctan2(M[1, 0], M[0, 0]) * 180 / np.pi
        #         angle = self.smoothing_alpha * angle + (1 - self.smoothing_alpha) * self.prev_angle
              
        #     else:
     
        #         angle = self.prev_angle
        #     M = cv2.getRotationMatrix2D((640 / 2, 480 / 2), angle, 1)
        #     # H, mask = cv2.findHomography(pts1, pts2, cv2.RANSAC, 3.0)
        #     # print(mask,inliers,"||||||||||||||||||||||||||||||||||||||||||||||")
        #     matches_mask = mask.ravel().tolist()
        #     filtered_shifts = [shifts[i] for i in range(len(shifts)) if matches_mask[i]]
        #     if len(filtered_shifts) > 0:
        #         # angle += np.arctan2(H[1, 0], H[0, 0]) * 180 / np.pi
        #         # angle = 0.3* angle + (1 - 0.3) * angle
        #         x = [s[0] for s in filtered_shifts]
        #         y = [s[1] for s in filtered_shifts]
        #         dx = (np.median(x) + flow_x) / 2 if x else flow_x
        #         dy = (np.median(y) + flow_y) / 2 if y else flow_y
        #         speed_x = dx / 0.1
        #         speed_y = dy / 0.1
        #         self.accel = [(speed_x - self.last_speeds[0]) / 0.1, (speed_y - self.last_speeds[1]) / 0.1]
        #         self.last_speeds = [speed_x, speed_y]
        #         print("angleangleangleangleangleangleangleangleangle",angle)
        #     else:
        #         dx = flow_x
        #         dy = flow_y
        #         self.last_speeds = [0, 0]
        #         self.accel = [0, 0]
        # else:
        #     dx = flow_x
        #     dy = flow_y
        #     speed_x = dx / 0.1
        #     speed_y = dy / 0.1
        #     self.accel = [(speed_x - self.last_speeds[0]) / 0.1, (speed_y - self.last_speeds[1]) / 0.1]
        #     self.last_speeds = [speed_x, speed_y]
        # logger.info(f"Homography time: {time.time() - homo_start:.3f}s")
        
        
       



        # glob_x, glob_y = local_to_global(dx, dy, self.alpha)
        # glob_x_filtered = filters[0].update(glob_x)
        # glob_y_filtered = filters[1].update(glob_y)

        # x_mov = glob_x_filtered * self.height * self.k_hor
        # y_mov = glob_y_filtered * self.height * self.k_vert

        # self.global_movement[0] -= x_mov
        # self.global_movement[1] -= y_mov
        # raw_data.write(f'{dx},{dy},{self.alpha},{glob_x},{glob_y},{self.height},{-x_mov},{-y_mov}\n')

        # new_local_movement = global_to_local(self.global_movement[0], self.global_movement[1], self.alpha)
        # self.local_movement = new_local_movement
        # self.x_movement = self.local_movement[0]
        # self.y_movement = self.local_movement[1]

        # self.opt_smooth[0].update_value(self.x_movement)
        # self.opt_smooth[1].update_value(self.y_movement)

        # draw_features(frame, p1)
        # # rows, cols = frame.shape
        #  # Поворот на 5 градусов
        # frame_rotated = cv2.warpAffine(frame, M, (640, 480))

        # self.frames['opt'] = frame_rotated
        # p0, desc0 = p1, desc1
        # logger.info(f"Feature flow total time: {time.time() - start_time:.3f}s")


    # def feature_flow(self, frame, filters):
    #     global desc0
    #     global p0

    #     good_matches = []
    #     x, y = [], []

    #     optical_flow_timer = time.time()
    #     # find features
    #     # frame = sharpen_image(frame)
    #     frame = frame.copy()
    #     gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    #     kp1, desc1 = detector.detectAndCompute(gray_frame, feature_mask)
    #     p1 = np.array([kp.pt for kp in kp1], dtype=np.float32).reshape(-1, 1, 2)
    #     # filter to center
    #     if p1 is not None and len(p1) > 0:
    #         p1, desc1 = filter_closest_points_desc(p1, desc1, (self.size[0] / 2, self.size[1] / 2))

    #     if desc1 is not None:
    #         desc1 = None if len(desc1) < 2 else desc1

    #     if desc0 is not None and desc1 is not None:
    #         matches = matcher.match(desc0, desc1)
    #         # Sort them in the order of their distance
    #         good_matches = sorted(matches, key=lambda x: x.distance)
    #     else:
    #         logger.warning('No features found')

    #     shifts = []
    #     for match in good_matches:
    #         # gather points coordinates
    #         pt1 = p0[match.queryIdx][0]
    #         pt2 = p1[match.trainIdx][0]

    #         shift = (pt2[0] - pt1[0], pt2[1] - pt1[1])
    #         shifts.append(shift)

    #     pts1 = np.float32([p0[m.queryIdx] for m in good_matches])
    #     pts2 = np.float32([p1[m.trainIdx] for m in good_matches])

    #     # find homography
    #     if len(pts1) > 5 and len(pts2) > 5:
    #         H, mask = cv2.findHomography(pts1, pts2, cv2.RANSAC, 5.0)
    #         matches_mask = mask.ravel().tolist()

    #         # filter matches utilizing RANSAC
    #         filtered_shifts = [shifts[i] for i in range(len(shifts)) if matches_mask[i]]

    #         for s in filtered_shifts:
    #             x.append(s[0])
    #             y.append(s[1])
    #         dx = 0
    #         dy = 0
    #         if len(filtered_shifts):
    #             dx = sum(x) / len(filtered_shifts)
    #             dy = sum(y) / len(filtered_shifts)
    #             speed_x = dx / 0.1
    #             speed_y = dy / 0.1
    #             self.accel = list(((speed_x - self.last_speeds[0]) / 0.1, (speed_y - self.last_speeds[1]) / 0.1))
    #             self.last_speeds = [speed_x, speed_y]
    #         else:
    #             self.last_speeds = [0, 0]
    #             self.accel = [0, 0]

    #         # if any([x > 10 for x in self.accel]):
    #         #     dx = dy = 0
    #         #     print('bad optflow accel')

    #         glob_x, glob_y = local_to_global(dx, dy, self.alpha)
    #         glob_x_filtered = filters[0].update(glob_x)
    #         glob_y_filtered = filters[1].update(glob_y)

    #         x_mov = glob_x_filtered * self.height * self.k_hor
    #         y_mov = glob_y_filtered * self.height * self.k_vert

    #         self.global_movement[0] -= x_mov
    #         self.global_movement[1] -= y_mov
    #         raw_data.write(f'{dx},{dy},{self.alpha},{glob_x},{glob_y},{self.height},{-x_mov},{-y_mov}\n')
    #         # corrected = kf.correct(self.global_movement[0], self.global_movement[1])
    #         # glob_x_filtered = filters[0].update(self.global_movement[0])
    #         # glob_y_filtered = filters[1].update(self.global_movement[1])
    #         # corrected = [glob_x_filtered, glob_y_filtered]

    #         new_local_movement = global_to_local(self.global_movement[0], self.global_movement[1], self.alpha)

    #         # self.movement_change[0] = new_local_movement[0] - self.local_movement[0]
    #         # self.movement_change[1] = new_local_movement[1] - self.local_movement[1]

    #         self.local_movement = new_local_movement

    #         self.x_movement = self.local_movement[0]
    #         self.y_movement = self.local_movement[1]

    #         self.opt_smooth[0].update_value(self.x_movement)
    #         self.opt_smooth[1].update_value(self.y_movement)

    #         draw_features(frame, p1)
    #     self.frames['opt'] = frame

    #     p0, desc0 = p1, desc1
    #     # print('opt fps =', 1/(time.time()-optical_flow_timer))

    def detect(self, frame, kf):
        global track
        global ctr

        detection_timer = time.time()

        results = self.model.track(frame, conf=0.6, verbose=False, persist=True)
        frame = results[0].plot()
        draw_the_cross(frame, self.size)

        result = results[0]
        boxes = result.cpu().boxes  # Boxes object

        # Convert to a numpy array with all data
        if boxes is not None and len(boxes) > 0:
            bboxes_xywh = boxes.xywh.numpy()  # [x_center, y_center, width, height]
            confidences = boxes.conf.numpy()
            class_ids = boxes.cls.numpy()
            if boxes.id is not None:
                track_ids = boxes.id.numpy()
            else:
                track_ids = np.empty(class_ids.shape)

            # Stack into an array
            detections = np.column_stack((bboxes_xywh, confidences, class_ids, track_ids))

            # Apply size checks
            widths = detections[:, 2]
            heights = detections[:, 3]
            size_filter = (widths >= 10) & (widths <= 630) & (heights >= 10) & (heights <= 470)
            detections = detections[size_filter]

            # Filter for bus detections
            # bus_detections = detections[detections[:, 5] == BUS_CLASS_ID]

            if len(detections) > 0:
                if self.state_machine.previous_track_id is not None:
                    # Look for detection with matching track ID
                    matching_detections = detections[detections[:, 6] == self.state_machine.previous_track_id]
                    if len(matching_detections) > 0:
                        # Use the detection with matching track ID
                        detection_data = matching_detections[0]
                    else:
                        # No matching track ID, reset or select nearest detection
                        self.state_machine.reset()
                        centers = detections[:, :2]
                        distances = np.linalg.norm(np.float32(centers - np.array((self.size[0] / 2, self.size[1] / 2))),
                                                   axis=1)
                        nearest_index = np.argmin(distances)
                        detection_data = detections[nearest_index]
                else:
                    # No previous track ID, select detection nearest to frame center
                    centers = detections[:, :2]

                    distances = np.linalg.norm(np.float32(centers - np.array((self.size[0] / 2, self.size[1] / 2))),
                                               axis=1)
                    nearest_index = np.argmin(distances)
                    detection_data = detections[nearest_index]

                # Extract detection and track ID
                detection = detection_data[:4]  # x_center, y_center, width, height
                track_id = detection_data[6]
            else:
                detection = None
                track_id = None
        else:
            detection = None
            track_id = None

        self.state_machine.update(detection, track_id)

        if self.state_machine.state == 'Confirmed Detected':
            if detection is not None:
                self.detected_object = detection[:2].tolist()
                draw_boxes(frame, self.size, self.detected_object, self.detected_object)
            else:
                self.detected_object = None
        else:
            self.detected_object = None

        # last_norm_vector = self.norm_vector if self.norm_vector else None
        self.vector, self.norm_vector = self.find_vector(self.detected_object)
        if self.norm_vector is not None:
            if not kf.inited:
                kf.set_init_state(*self.norm_vector)
            self.norm_vector = list(kf.correct(*self.norm_vector))

            self.det_smooth[0].update_value(self.norm_vector[0])
            self.det_smooth[1].update_value(self.norm_vector[1])
        else:
            self.det_smooth[0].update_value(None)
            self.det_smooth[1].update_value(None)

        write_frame_text(frame, self.alt, self.local_movement, self.global_movement, self.ctrls, self.det_dist,
                         self.stable_det, self.opt_control, self.det_control,self.state_machine.state, self.opt_pid,
                         self.det_pid, self.q, self.r)
        self.frames['det'] = frame


    def run_all(self):
        global vertical_movement, horizontal_movement
        global p0, desc0

        self.model = YOLO('models/best_m_769.engine')
        # self.model = YOLO('best_half.engine', task='detect')

        self.last_pred = None
        det_kf = KalmanFilter(R=np.eye(2, dtype=np.float32) * 0.5, Q=np.eye(4, dtype=np.float32) * 0.01)
        opt_kf = KalmanFilter(R=np.eye(2, dtype=np.float32) * 0.5, Q=np.eye(4, dtype=np.float32) * 0.01)
        # det_lp_filters = [lowPassFilter(0.88176521, 0.0591174), lowPassFilter(0.88176521, 0.0591174)]
        opt_lp_filters = [lowPassFilter(0.88176521, 0.0591174), lowPassFilter(0.88176521, 0.0591174)]
        # opt_writer, det_writer = get_writers(self.size)

        thread1 = None
        thread2 = None
        fps_ctr = 0

        self.initialized = True

        while not self._stop_event.is_set():
            loop_timer = time.time()

            ret, shared_frame = self.cap.read()

            if not ret:
                print('No frame')
                continue

            shared_frame = cv2.undistort(shared_frame, camMatrix, distCoef, None)

            # shared_frame = enhance(shared_frame, b1, b2, b3)
            if self.optflow:
                if thread1 is None:
                    thread1 = threading.Thread(target=self.feature_flow, args=(shared_frame, opt_lp_filters,opt_kf))
                    thread1.start()

                elif not thread1.is_alive():
                    thread1 = threading.Thread(target=self.feature_flow, args=(shared_frame, opt_lp_filters,opt_kf))
                    thread1.start()

                if self.frames['opt'] is not None:
                    cv2.imshow('opt', self.frames['opt'])

            if self.detection:
                if thread2 is None:
                    thread2 = threading.Thread(target=self.detect, args=(shared_frame, det_kf,))
                    thread2.start()
                elif not thread2.is_alive():
                    thread2 = threading.Thread(target=self.detect, args=(shared_frame, det_kf,))
                    thread2.start()
      
                if self.frames['det'] is not None:
                    cv2.imshow('det', self.frames['det'])

            if self.frame_flask.full():
                try:
                    self.frame_flask.get_nowait()
                except queue.Empty:
                    pass
                            # print("No items in the queue at the moment.")
            try:
                # if self.optflow:
                #     self.frame_flask.put_nowait(self.frames['opt'])
                # elif self.detection:
                #     self.frame_flask.put_nowait(self.frames['det'])
                # else :
                    self.frame_flask.put_nowait(shared_frame)
            except queue.Full:
                pass
            key = cv2.waitKey(1)
            if key == ord('q'):
                break

            # print('loop fps =', 1 / (time.time() - loop_timer))

        cv2.destroyAllWindows()
        self.cap.release()

        if thread1 is not None:
            if thread1.is_alive():
                thread1.join()
        if thread2 is not None:
            if thread2.is_alive():
                thread2.join()
    
    def run_flask(self,frame,telemetry,movement,start):
        flask = FlaskStreamer(frame,telemetry,movement,start)
        flask.run()

    def run(self):
        thread3 = threading.Thread(target=self.run_flask, args=(self.frame_flask,self.telemetry, self.global_movement,self.run_all,))
        thread3.start()