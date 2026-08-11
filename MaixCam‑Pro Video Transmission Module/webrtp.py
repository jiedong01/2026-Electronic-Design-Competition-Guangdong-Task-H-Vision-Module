from maix import (
    app,
    camera,
    display,
    err,
    image,
    network,
    time,
    webrtc
)


# ============================================================
# MaixPy 4.12.5
# 使用系统已有 WiFi 热点 + WebRTC + 本机屏幕预览
# 不关闭热点，不重新创建热点
# ============================================================

PROFILE = "720p"

EXPECTED_SSID = "n1_aku"
EXPECTED_IP = "192.168.95.1"

if PROFILE == "1080p":
    WIDTH = 1920
    HEIGHT = 1080
    FPS = 30
    BITRATE = 5_000_000
else:
    WIDTH = 1280
    HEIGHT = 720
    FPS = 30
    BITRATE = 3_000_000

PREVIEW_WIDTH = 320
PREVIEW_HEIGHT = 224

wifi = None
cam = None
preview_cam = None
disp = None
server = None


try:
    # --------------------------------------------------------
    # 1. 等待系统中已经配置好的热点启动
    # --------------------------------------------------------
    print("[1/4] Wait for existing Wi-Fi AP")

    wifi = network.wifi.Wifi()

    ap_ip = ""

    # 开机时 WiFi 服务可能还没完全启动，最多等待 15 秒
    for i in range(30):
        ap_ip = wifi.get_ip()

        if wifi.is_ap_mode() and ap_ip:
            break

        print("Waiting for Wi-Fi AP:", i + 1)
        time.sleep_ms(500)

    if not wifi.is_ap_mode():
        raise RuntimeError(
            "Wi-Fi is not in AP mode. "
            "Please configure AP mode in system settings."
        )

    if not ap_ip:
        raise RuntimeError("Wi-Fi AP has no IP address")

    play_url = "http://{}:8000".format(ap_ip)

    print("Wi-Fi AP is ready")
    print("Expected SSID:", EXPECTED_SSID)
    print("AP IP:", ap_ip)
    print("PAD OPEN:", play_url)

    if ap_ip != EXPECTED_IP:
        print(
            "WARNING: Current IP is {}, not {}".format(
                ap_ip,
                EXPECTED_IP
            )
        )

    # --------------------------------------------------------
    # 2. 打开主摄像头
    # --------------------------------------------------------
    print("[2/4] Open main camera")

    cam = camera.Camera(
        WIDTH,
        HEIGHT,
        image.Format.FMT_YVU420SP,
        fps=FPS,
        buff_num=3
    )

    try:
        cam.skip_frames(5)
    except Exception as e:
        print("Warm-up skipped:", e)

    # --------------------------------------------------------
    # 3. 创建本机屏幕预览通道
    # --------------------------------------------------------
    print("[3/4] Open preview channel")

    preview_cam = cam.add_channel(
        PREVIEW_WIDTH,
        PREVIEW_HEIGHT,
        image.Format.FMT_RGB888,
        fps=FPS,
        buff_num=3
    )

    disp = display.Display()

    print(
        "WebRTC camera: {}x{} @ {} fps".format(
            WIDTH,
            HEIGHT,
            FPS
        )
    )

    print(
        "Local preview: {}x{}".format(
            PREVIEW_WIDTH,
            PREVIEW_HEIGHT
        )
    )

    # --------------------------------------------------------
    # 4. 启动 WebRTC
    # --------------------------------------------------------
    print("[4/4] Start WebRTC")

    server = webrtc.WebRTC(
        stream_type=webrtc.WebRTCStreamType.WEBRTC_STREAM_H264,
        rc_type=webrtc.WebRTCRCType.WEBRTC_RC_CBR,
        bitrate=BITRATE,
        gop=30
    )

    ret = server.bind_camera(cam)
    err.check_raise(ret, "bind_camera failed")

    ret = server.start()
    err.check_raise(ret, "WebRTC start failed")

    print("")
    print("========================================")
    print("WebRTC READY")
    print("Local preview: ON")
    print("Connect Pad to:", EXPECTED_SSID)
    print("Open Chrome:", play_url)
    print("========================================")

    timeout_count = 0

    while not app.need_exit():
        try:
            img = preview_cam.read()

            if img is not None:
                disp.show(
                    img,
                    fit=image.Fit.FIT_CONTAIN
                )

            timeout_count = 0

        except Exception as e:
            message = str(e).lower()

            if "camera read" in message or "timeout" in message:
                timeout_count += 1

                if timeout_count == 1 or timeout_count % 100 == 0:
                    print(
                        "Preview timeout, retry:",
                        timeout_count
                    )

                time.sleep_ms(10)
                continue

            raise

        time.sleep_ms(1)


except Exception as e:
    print("")
    print("========== ERROR ==========")
    print(type(e).__name__ + ":", e)
    print("===========================")

    while not app.need_exit():
        time.sleep_ms(500)


finally:
    if server is not None:
        try:
            server.stop()
        except Exception:
            pass

    if preview_cam is not None:
        try:
            preview_cam.close()
        except Exception:
            pass

    if cam is not None:
        try:
            cam.close()
        except Exception:
            pass

    if disp is not None:
        try:
            disp.close()
        except Exception:
            pass