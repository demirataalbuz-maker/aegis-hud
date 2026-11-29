"""İsteğe bağlı OpenCV webcam bindirmeli (AR overlay) masaüstü test arayüzü.

'opencv-python' kurulu olduğunda 'python3 main.py --view webcam' ile çalışır.
"""

from __future__ import annotations

import time
from typing import Any, Dict

from core.fusion import SensorFusionEngine


def run_webcam_overlay(engine: SensorFusionEngine, config: Dict[str, Any], camera_index: int = 0) -> None:
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "Webcam bindirme modu için 'opencv-python' gerekli: pip install opencv-python"
        ) from exc

    hud_cfg = config.get("hud", {})
    width = int(hud_cfg.get("width", 640))
    height = int(hud_cfg.get("height", 480))

    cap = cv2.VideoCapture(camera_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not cap.isOpened():
        raise RuntimeError(f"Webcam #{camera_index} açılamadı.")

    last_t = time.monotonic()
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            frame = cv2.resize(frame, (width, height))

            now = time.monotonic()
            dt = max(0.005, min(0.1, now - last_t))
            last_t = now

            state = engine.step(dt)

            # Hedef kutularını kamera görüntüsünün üstüne çiz
            for pt in state.projected:
                if not pt.in_fov:
                    continue
                x0 = int(pt.u_px - pt.box_w_px / 2)
                y0 = int(pt.v_px - pt.box_h_px / 2)
                x1 = int(pt.u_px + pt.box_w_px / 2)
                y1 = int(pt.v_px + pt.box_h_px / 2)
                cv2.rectangle(frame, (x0, y0), (x1, y1), (48, 59, 255), 2)
                cv2.putText(
                    frame,
                    f"CANLI #{pt.track.track_id} {pt.track.distance_m:.2f}m ({pt.track.state_label})",
                    (x0, max(22, y0 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (60, 80, 255),
                    2,
                )

            # Üst ve alt telemetri
            rf = state.rf_alert
            rf_color = (0, 214, 255) if rf.detected else (150, 170, 180)
            cv2.putText(
                frame,
                f"AEGIS-HUD | KILIT: {state.lock_state} | CANLI: {len(state.projected)}",
                (12, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (118, 230, 0),
                2,
            )
            cv2.putText(
                frame,
                f"RF: {rf.source_type} (+{rf.delta_db:.1f} dB)",
                (12, height - 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                rf_color,
                2,
            )

            cv2.imshow("AegisHUD - Webcam AR Test (Cikis: Q)", frame)
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()
        engine.close()
