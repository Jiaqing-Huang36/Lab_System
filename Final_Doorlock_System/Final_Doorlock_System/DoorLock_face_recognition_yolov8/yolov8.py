import cv2
import numpy as np
import face_recognition
import requests
import os
import glob
import time
import threading
from flask import Flask, Response
from ultralytics import YOLO
from PIL import ImageFont, ImageDraw, Image

# ====================== 配置区域 ======================
ESP32_BASE_URL = "http://192.168.204.219/"      # 修改为你的 ESP32 IP
ESP32_FACE_API = ESP32_BASE_URL + "face_result"
MODEL_PATH = 'yolov8n-face.pt'
ENROLL_DIR = "enroll_faces"
DISTANCE_THRESHOLD = 0.55
DETECT_INTERVAL = 0.3          # 检测间隔（秒）
FRAME_SKIP = 1                  # 每几帧检测一次
STATIC_CAPTURE_INTERVAL = 0.1   # 静态抓图间隔（仅当无法使用流时）
FONT_PATH = "C:/Windows/Fonts/simhei.ttf"   # Windows 中文字体，Linux 可改为其他

# 图像预处理开关（提高低分辨率识别率）
ENABLE_CLAHE = True
ENABLE_SHARPEN = True
ENABLE_UPSCALE = True
UPSCALE_FACTOR = 2

HTTP_HOST = '0.0.0.0'
HTTP_PORT = 5000

current_frame = None
frame_lock = threading.Lock()
# ====================================================

def preprocess_face_image(img):
    """对检测到的人脸区域进行预处理，返回 RGB 图像"""
    if img is None or img.size == 0:
        return None
    # 转为灰度（CLAHE 需要）
    if len(img.shape) == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    else:
        gray = img
    # CLAHE 增强对比度
    if ENABLE_CLAHE:
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
        gray = clahe.apply(gray)
    # 锐化
    if ENABLE_SHARPEN:
        kernel = np.array([[-1,-1,-1], [-1,9,-1], [-1,-1,-1]])
        gray = cv2.filter2D(gray, -1, kernel)
    # 放大
    if ENABLE_UPSCALE:
        h, w = gray.shape
        gray = cv2.resize(gray, (w * UPSCALE_FACTOR, h * UPSCALE_FACTOR), interpolation=cv2.INTER_CUBIC)
    # 转回 BGR 再转 RGB（face_recognition 需要 RGB）
    rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
    return rgb

def get_encoding_with_rotation(face_rgb, angles=[-30, -20, -10, 0, 10, 20, 30]):
    """尝试旋转人脸图像以提取特征"""
    if face_rgb is None:
        return None
    h, w = face_rgb.shape[:2]
    center = (w // 2, h // 2)
    for angle in angles:
        M = cv2.getRotationMatrix2D(center, angle, 1.0)
        rotated = cv2.warpAffine(face_rgb, M, (w, h), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=(0,0,0))
        encodings = face_recognition.face_encodings(rotated)
        if encodings:
            return encodings[0]
    return None

def load_enrollment_encodings(model):
    """加载录入照片的人脸特征编码"""
    if not os.path.exists(ENROLL_DIR):
        os.makedirs(ENROLL_DIR)
        print(f"创建录入目录: {ENROLL_DIR}，请将人脸照片放入")
        return {}

    img_extensions = ["*.jpg", "*.jpeg", "*.png"]
    enroll_files = []
    for ext in img_extensions:
        enroll_files.extend(glob.glob(os.path.join(ENROLL_DIR, ext)))
    if not enroll_files:
        print("未找到录入照片")
        return {}

    enroll_encodings = {}
    for file_path in enroll_files:
        person_name = os.path.splitext(os.path.basename(file_path))[0]
        print(f"处理: {person_name} ({file_path})")
        img = cv2.imread(file_path)
        if img is None:
            continue
        # 使用 YOLO 检测人脸（确保录入照片中有人脸）
        results = model(img)
        if results[0].boxes is None or len(results[0].boxes) == 0:
            print("  未检测到人脸，跳过")
            continue
        boxes = results[0].boxes.xyxy.cpu().numpy()
        areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
        max_idx = np.argmax(areas)
        x1, y1, x2, y2 = boxes[max_idx].astype(int)
        face_img = img[y1:y2, x1:x2]
        # 预处理后提取特征
        face_rgb = preprocess_face_image(face_img)
        if face_rgb is None:
            continue
        encodings = face_recognition.face_encodings(face_rgb)
        if encodings:
            enroll_encodings[person_name] = encodings[0]
            print(f"  成功加载 {person_name}")
        else:
            print("  特征提取失败")
    return enroll_encodings

def notify_esp32(name, success):
    """向 ESP32 发送识别结果"""
    try:
        payload = {"name": name, "success": success}
        resp = requests.post(ESP32_FACE_API, json=payload, timeout=1)
        if resp.status_code != 200:
            print(f"Notify ESP32 failed: {resp.status_code}")
        else:
            print(f"Notify ESP32 success: {name} -> {success}")
    except Exception as e:
        print(f"Notify ESP32 error: {e}")

def draw_chinese_text(frame, text, position, font_path, font_size=24, color=(0,255,0)):
    """在 OpenCV 图像上绘制中文"""
    frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    pil_img = Image.fromarray(frame_rgb)
    draw = ImageDraw.Draw(pil_img)
    try:
        font = ImageFont.truetype(font_path, font_size)
    except:
        font = ImageFont.load_default()
    draw.text(position, text, font=font, fill=color)
    return cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)

def find_working_stream(base_url):
    """尝试常见的 MJPEG 流地址"""
    candidates = ["/stream", "/mjpeg/1", "/video", "/cam/stream", "/"]
    for path in candidates:
        url = base_url + path
        print(f"尝试连接: {url}")
        cap = cv2.VideoCapture(url)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret and frame is not None:
                print(f"成功打开流: {url}")
                return cap
            else:
                cap.release()
    return None

def get_static_image(base_url):
    """尝试抓取静态图片"""
    candidates = ["/capture", "/jpg", "/image", "/photo", "/cam/photo"]
    for path in candidates:
        url = base_url + path
        try:
            resp = requests.get(url, timeout=2)
            if resp.status_code == 200 and 'image' in resp.headers.get('Content-Type', ''):
                img_array = np.asarray(bytearray(resp.content), dtype=np.uint8)
                img = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
                if img is not None:
                    return img
        except:
            continue
    return None

def init_video_source():
    """初始化视频源，返回 (cap, use_static)"""
    cap = find_working_stream(ESP32_BASE_URL)
    if cap is not None:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print("使用 MJPEG 流模式")
        return cap, False
    else:
        print("未找到流，切换到静态图片抓取模式")
        if get_static_image(ESP32_BASE_URL) is None:
            print("无法获取静态图片，请检查IP和网络")
            return None, True
        print("静态图片抓取模式可用")
        return None, True

# ---------- Flask 服务 ----------
app = Flask(__name__)

@app.route('/')
def index():
    return """
    <html>
    <head><title>人脸识别实时视频</title></head>
    <body>
        <h1>人脸识别结果</h1>
        <img src="/video_feed" width="640" height="480" />
    </body>
    </html>
    """

@app.route('/video_feed')
def video_feed():
    def generate():
        global current_frame, frame_lock
        while True:
            with frame_lock:
                if current_frame is None:
                    time.sleep(0.01)
                    continue
                ret, jpeg = cv2.imencode('.jpg', current_frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ret:
                    continue
                frame_data = jpeg.tobytes()
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + frame_data + b'\r\n')
            time.sleep(0.03)
    return Response(generate(), mimetype='multipart/x-mixed-replace; boundary=frame')

# ---------- 主处理线程 ----------
def capture_and_process():
    global current_frame, frame_lock
    print("加载YOLO人脸检测模型...")
    model = YOLO(MODEL_PATH)

    print("加载录入人脸特征...")
    enroll_encodings = load_enrollment_encodings(model)
    if not enroll_encodings:
        print("无可用的录入人脸，程序退出")
        return

    cap, use_static = init_video_source()
    if cap is None and not use_static:
        print("无法初始化视频源，程序退出")
        return

    print("\n开始实时人脸识别，访问 http://{}:{}/ 观看视频流...".format(HTTP_HOST, HTTP_PORT))
    last_detect = 0
    last_capture = 0
    frame_count = 0
    last_notify_time = 0
    NOTIFY_COOLDOWN = 3  # 秒，避免频繁开锁

    while True:
        if use_static:
            now = time.time()
            if now - last_capture >= STATIC_CAPTURE_INTERVAL:
                frame = get_static_image(ESP32_BASE_URL)
                last_capture = now
                if frame is None:
                    time.sleep(0.05)
                    continue
            else:
                time.sleep(0.01)
                continue
        else:
            ret, frame = cap.read()
            if not ret:
                print("流中断，重连...")
                cap.release()
                cap, use_static = init_video_source()
                if cap is None and not use_static:
                    break
                continue

        frame_count += 1
        if frame_count % FRAME_SKIP != 0:
            continue

        now = time.time()
        if now - last_detect >= DETECT_INTERVAL:
            last_detect = now
            # 人脸检测
            results = model(frame)
            if results[0].boxes is not None and len(results[0].boxes) > 0:
                boxes = results[0].boxes.xyxy.cpu().numpy()
                areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
                best_idx = np.argmax(areas)
                x1, y1, x2, y2 = boxes[best_idx].astype(int)
                face_img = frame[y1:y2, x1:x2]
                # 预处理
                face_rgb = preprocess_face_image(face_img)
                if face_rgb is not None:
                    test_encoding = get_encoding_with_rotation(face_rgb)
                    if test_encoding is not None:
                        best_name = None
                        best_dist = 1.0
                        for name, enc in enroll_encodings.items():
                            dist = np.linalg.norm(test_encoding - enc)
                            if dist < best_dist:
                                best_dist = dist
                                best_name = name
                        success = best_dist <= DISTANCE_THRESHOLD
                        # 发送通知（冷却）
                        if success and (time.time() - last_notify_time > NOTIFY_COOLDOWN):
                            last_notify_time = time.time()
                            notify_esp32(best_name, True)
                        # 绘制结果
                        if success:
                            label = f"{best_name} ({best_dist:.2f})"
                            color = (0,255,0)
                        else:
                            label = f"Unknown ({best_dist:.2f})"
                            color = (0,0,255)
                        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                        text_y = y1 - 10 if y1 - 10 > 20 else y1 + 20
                        frame = draw_chinese_text(frame, label, (x1, text_y), FONT_PATH, 20, color)
                    else:
                        # 无法编码
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0,255,255), 2)
                        frame = draw_chinese_text(frame, "无法编码", (x1, y1-10), FONT_PATH, 20, (0,255,255))
                else:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0,255,255), 2)
            else:
                # 无检测到人脸
                pass

        # 更新全局帧
        with frame_lock:
            current_frame = frame.copy()

        # 本地预览（可选）
        cv2.imshow("Local Preview", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    if not use_static:
        cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    # 启动视频采集线程
    capture_thread = threading.Thread(target=capture_and_process, daemon=True)
    capture_thread.start()
    # 启动 Flask 服务
    app.run(host=HTTP_HOST, port=HTTP_PORT, threaded=True)