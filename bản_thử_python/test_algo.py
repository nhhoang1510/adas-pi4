import argparse
import os
import time

import cv2
import numpy as np

from adas_algorithm import ADASAlgorithmPipeline


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video", nargs="?", default=os.environ.get("ADAS_TEST_VIDEO", "test_chuan.mp4"))
    ap.add_argument("--frames", type=int, default=600)
    ap.add_argument("--out", default="adas_out.mp4")
    ap.add_argument("--weights", default=None)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--no-assert", action="store_true", help="Chỉ in số liệu, không kiểm tra đạt/không đạt")
    args = ap.parse_args()

    print(f"[TEST] Đang mở video: {args.video}")
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit(f"[LỖI] Không thể mở video: {args.video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0

    pipe = ADASAlgorithmPipeline(weights=args.weights, device=args.device, lane_cadence=5)
    if pipe.yolop_engine is None:
        raise SystemExit("[LỖI] Không có engine YOLOPv2, kết quả test vô nghĩa.")

    writer = None
    lat, n = [], 0
    modes, leads = {}, 0
    thr = {0: 0, 1: 0, 2: 0}
    lead_ids = []

    print("-" * 92)
    print(f"{'F':<6}{'ms':<8}{'MODE':<11}{'STATUS':<17}{'OFF(m)':<9}{'LEAD':<16}{'TTC':<7}THR")
    print("-" * 92)

    try:
        while n < args.frames:
            ok, frame = cap.read()
            if not ok:
                break
            n += 1
            t0 = time.perf_counter()
            r = pipe.process_frame(frame, timestamp=n / fps)     # timestamp theo thời gian video
            lat.append((time.perf_counter() - t0) * 1000)

            lead = r.adas_res["fcw"]["lead_vehicle"]
            modes[r.lane_mode] = modes.get(r.lane_mode, 0) + 1
            leads += int(r.has_lead)
            thr[r.threat_level] = thr.get(r.threat_level, 0) + 1
            lead_ids.append(lead["track_id"] if lead else None)

            if writer is None:
                h, w = r.annotated_frame.shape[:2]
                writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            writer.write(r.annotated_frame)

            if n % 10 == 0:
                ttc = f"{lead['ttc']:.1f}" if lead and lead.get("ttc") else "--"
                ld = f"#{lead['track_id']} {lead['dist_m']:.1f}m" if lead else "--"
                print(f"{n:<6}{lat[-1]:<8.1f}{r.lane_mode:<11}{r.lane_status:<17}"
                      f"{r.lane_offset_m:<+9.2f}{ld:<16}{ttc:<7}{r.threat_level}")
    except KeyboardInterrupt:
        print("\n[TEST] Dừng bởi người dùng.")

    cap.release()
    if writer:
        writer.release()
    if n == 0:
        raise SystemExit("[LỖI] Không đọc được frame nào.")

    lat = np.array(lat)
    # Số lần lead đổi ID (đo độ ổn định tracking): càng thấp càng tốt
    id_switches = sum(1 for a, b in zip(lead_ids, lead_ids[1:]) if a is not None and b is not None and a != b)

    print("\n=== TỔNG KẾT ===")
    print(f"Frames: {n} | Latency ms: mean {lat.mean():.1f}, p95 {np.percentile(lat, 95):.1f}, max {lat.max():.1f}")
    print(f"Lane mode: { {k: f'{v / n:.0%}' for k, v in modes.items()} }")
    print(f"Có xe dẫn đầu: {leads / n:.0%} | Số lần lead đổi ID: {id_switches} | Mức nguy cơ: {thr}")
    print(f"Video đầu ra: {args.out}")

    if args.no_assert:
        return
    assert modes.get("NONE", 0) / n < 0.3, "Mất vạch làn quá 30% số frame"
    assert thr.get(2, 0) / n < 0.2, "Báo nguy hiểm quá nhiều trên video bình thường (nghi báo ảo)"
    assert id_switches <= max(3, n // 100), f"Lead đổi ID quá nhiều ({id_switches} lần): tracking chưa ổn định"
    print("[PASS] Smoke test đạt.")


if __name__ == "__main__":
    main()