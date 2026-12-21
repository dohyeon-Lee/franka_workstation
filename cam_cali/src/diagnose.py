"""Camera-only board inspection. Does not instantiate ROS or a robot connection."""
from datetime import datetime
import json
import time

import cv2

from .geometry import inspect_board
from .runtime import ZedViews


def diagnose(config, once=False):
    from .main import private_path
    destination = private_path(config['output_root']).parent / 'camera_diagnostics' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    destination.mkdir(parents=True)
    print('DETECTION ONLY: no NUC connection, controller setup, HOME, or robot commands.', flush=True)
    print('Diagnostics:', destination, flush=True)
    views = ZedViews(config)
    last_print = 0
    start = time.monotonic()
    try:
        while True:
            images = views.read()
            # Let automatic exposure settle before the diagnostic snapshot.
            if time.monotonic() - start < 1.5:
                continue
            report = {}
            for key, image in images.items():
                info = inspect_board(image, views.info[key]['K'], config)
                report[key] = {k: info[k] for k in ['ok', 'marker_count', 'charuco_count', 'error']}
                report[key].update(camera=views.info[key], image_file=key+'.png')
                overlay = image.copy()
                if info['marker_ids'] is not None:
                    cv2.aruco.drawDetectedMarkers(overlay, info['marker_corners'], info['marker_ids'])
                scale = min(1., config['view_max_width']/image.shape[1], config['view_max_height']/image.shape[0])
                display = cv2.resize(overlay, None, fx=scale, fy=scale)
                text = f"{key}: markers={info['marker_count']} corners={info['charuco_count']}"
                cv2.putText(display, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .5, (0,255,0) if info['ok'] else (0,100,255), 1)
                cv2.putText(display, 'DETECT ONLY - NO ROBOT MOVEMENT - Q: exit', (10, 48), cv2.FONT_HERSHEY_SIMPLEX, .45, (255,255,255), 1)
                if not once:
                    cv2.imshow('Detection: '+key, display)
                if once or time.monotonic()-last_print > 3:
                    cv2.imwrite(str(destination / (key+'.png')), image)
                    cv2.imwrite(str(destination / (key+'_markers.png')), overlay)
            if once or time.monotonic()-last_print > 3:
                (destination/'detection.json').write_text(json.dumps(report, indent=2))
                for key, item in report.items():
                    print(key, 'markers=', item['marker_count'], 'corners=', item['charuco_count'], item['error'] or 'READY', flush=True)
                last_print = time.monotonic()
            if once:
                return 0 if all(item['ok'] for item in report.values()) else 2
            if cv2.waitKey(1) & 0xff in (ord('q'), 27):
                return 0
    finally:
        views.close()
        if not once:
            cv2.destroyAllWindows()
