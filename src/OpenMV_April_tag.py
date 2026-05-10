import sensor, image, time, math

sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=1500)

sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=16667)

clock = time.clock()

# ==============================
# 태그 설정
# ==============================
TAG_IDS = [7, 16, 17]

ZONE_NAME = {
    7: "ZONE1",
    16: "ZONE2",
    17: "ZONE3"
}

# 도착 기준 거리
# 의미: 카메라 기준으로 태그/벽 앞에서 약 40cm 지점
TARGET_DIST_CM = 40.0

# 실제 AprilTag 한 변 길이
TAG_SIZE_M = 0.10

# 초점거리 보정값
# 일단 네가 실험한 220 기준 데이터에 보정식을 추가하는 방식
FOCAL_LENGTH_PX = 220.0

# ==============================
# 필터 계수
# ==============================
ALPHA_YAW = 0.12
ALPHA_DIST = 0.18

# ==============================
# 도착 판정 기준
# ==============================
YAW_TH = 6.0
STOP_DIST_TH = 2.0
STOP_STABLE_COUNT = 5

yaw_f = 0.0
dist_f = TARGET_DIST_CM

stop_count = 0
last_tag_id = -1


# ==============================
# 새 펌웨어 / 구 펌웨어 둘 다 대응
# ==============================
def get_val(obj, name):
    v = getattr(obj, name)
    if callable(v):
        return v()
    return v


# ==============================
# 기본 함수
# ==============================
def lpf(prev, new, alpha):
    return (1.0 - alpha) * prev + alpha * new


def wrap_angle_deg(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


def estimate_distance_cm(px_width):
    if px_width <= 0:
        return -1
    return ((TAG_SIZE_M * FOCAL_LENGTH_PX) / px_width) * 100.0


# 실험값 기반 거리 보정식
# 실제 40cm -> 기존 출력 43.8cm 같은 식으로 크게 나오는 오차 줄이는 용도
def calibrate_distance_cm(d):
    return 0.8421 * d + 3.287


# 요각 때문에 태그 폭이 작아져서 거리가 길게 튀는 문제 보정
def correct_distance_by_yaw(d_cm, yaw_deg):
    c = math.cos(math.radians(abs(yaw_deg)))

    # 너무 비스듬한 경우 cos 값이 너무 작아져서 과보정되는 것 방지
    if c < 0.65:
        c = 0.65

    return d_cm * c


def tag_width_px(corners):
    # 태그 위쪽 변 길이
    w1 = math.sqrt((corners[1][0] - corners[0][0]) ** 2 +
                   (corners[1][1] - corners[0][1]) ** 2)

    # 태그 아래쪽 변 길이
    w2 = math.sqrt((corners[2][0] - corners[3][0]) ** 2 +
                   (corners[2][1] - corners[3][1]) ** 2)

    return (w1 + w2) / 2.0


def get_yaw(tag, corners):
    # 1순위: OpenMV AprilTag y_rotation 사용
    try:
        yaw_rad = get_val(tag, "y_rotation")
        yaw = math.degrees(yaw_rad)
    except:
        # 2순위: rotation 값 사용
        try:
            rot_rad = get_val(tag, "rotation")
            yaw = math.degrees(rot_rad)
        except:
            # 3순위: 태그 윗변 기울기로 대체
            dx = corners[1][0] - corners[0][0]
            dy = corners[1][1] - corners[0][1]
            yaw = math.degrees(math.atan2(dy, dx))

    yaw = wrap_angle_deg(yaw)
    return yaw


# ==============================
# 메인 루프
# ==============================
while True:
    clock.tick()
    img = sensor.snapshot()

    tags = img.find_apriltags(families=image.TAG36H11)

    found = None
    found_width = 0

    # 7, 16, 17번 태그 중 가장 크게 보이는 태그 선택
    for t in tags:
        tag_id_temp = get_val(t, "id")

        if tag_id_temp in TAG_IDS:
            corners_temp = get_val(t, "corners")
            w_temp = tag_width_px(corners_temp)

            if w_temp > found_width:
                found = t
                found_width = w_temp

    if found is not None:
        tag_id = get_val(found, "id")
        zone = ZONE_NAME[tag_id]

        if tag_id != last_tag_id:
            stop_count = 0
            last_tag_id = tag_id

        cx = get_val(found, "cx")
        cy = get_val(found, "cy")
        rect = get_val(found, "rect")
        corners = get_val(found, "corners")

        # ==============================
        # yaw 계산
        # ==============================
        yaw_raw = get_yaw(found, corners)
        yaw_f = lpf(yaw_f, yaw_raw, ALPHA_YAW)

        # ==============================
        # 거리 계산
        # 1. 태그 픽셀 폭 기반 기본거리
        # 2. 실험값 기반 보정
        # 3. 요각 cos 보정
        # 4. LPF로 흔들림 완화
        # ==============================
        tag_w_px = tag_width_px(corners)

        dist_raw = estimate_distance_cm(tag_w_px)
        dist_cal = calibrate_distance_cm(dist_raw)
        dist_yaw = correct_distance_by_yaw(dist_cal, yaw_raw)

        if dist_yaw > 0:
            dist_f = lpf(dist_f, dist_yaw, ALPHA_DIST)

        dist_err = dist_f - TARGET_DIST_CM

        # ==============================
        # 도착 판정
        # 거리도 맞고, 요각도 작아야 도착
        # ==============================
        dist_ok = abs(dist_err) < STOP_DIST_TH
        yaw_ok = abs(yaw_f) < YAW_TH

        if dist_ok and yaw_ok:
            stop_count += 1
        else:
            stop_count = 0

        if stop_count >= STOP_STABLE_COUNT:
            arrived = 1
            state = "TAG_ARRIVED"
        else:
            arrived = 0
            state = "TAG_FOUND"

        # ==============================
        # 화면 표시
        # ==============================
        img.draw_rectangle(rect, color=255)
        img.draw_cross(cx, cy, color=255)

        img.draw_string(5, 5,   "STATE:%s" % state, color=255)
        img.draw_string(5, 20,  "ID:%d %s" % (tag_id, zone), color=255)
        img.draw_string(5, 35,  "D:%.1fcm" % dist_f, color=255)
        img.draw_string(5, 50,  "YAW:%.1f" % yaw_f, color=255)
        img.draw_string(5, 65,  "ARR:%d" % arrived, color=255)


        # ==============================
        # 출력창 출력
        # ==============================
        print("STATE={} | ID={} | ZONE={} | D={:.2f} | YAW={:.2f} | ARRIVED={} | FPS={:.2f}".format(
            state,
            tag_id,
            zone,
            dist_raw,
            dist_cal,
            dist_yaw,
            dist_f,
            yaw_f,
            arrived,
            clock.fps()
        ))

    else:
        stop_count = 0
        last_tag_id = -1

        img.draw_string(5, 5, "NO TAG", color=255)

        print("STATE=NO_TAG | ID=NONE | ARRIVED=0 | FPS={:.2f}".format(
            clock.fps()
        ))
