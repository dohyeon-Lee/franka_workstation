"""Native-image UV geometry and readable overlays, including offscreen points."""
import cv2
import numpy as np

from src.geometry import detect_board, project


def camera_transform(G, result, key):
    return (G @ np.asarray(result['T_ee_wrist']) if key == result['config']['wrist_camera']
            else np.asarray(result['T_base_external']))


def point_projection(point_base, T_base_camera, K, image_size):
    point = np.linalg.inv(T_base_camera) @ np.r_[point_base, 1.]
    if not np.isfinite(point).all():
        return {'status': 'invalid', 'uv': None, 'camera_z_m': None}
    if point[2] <= 1e-5:
        return {'status': 'behind', 'uv': None, 'camera_z_m': float(point[2])}
    uvw = np.asarray(K) @ point[:3]
    uv = uvw[:2]/uvw[2]
    inside = 0 <= uv[0] < image_size[0] and 0 <= uv[1] < image_size[1]
    return {'status': 'inside' if inside else 'outside', 'uv': uv.tolist(), 'camera_z_m': float(point[2])}


def edge_indicator(uv, size, margin=24):
    """Intersect the centre-to-UV ray with the display border; UV stays unchanged."""
    width, height = size
    centre = np.array([(width-1)/2, (height-1)/2])
    direction = np.asarray(uv)-centre
    if not np.isfinite(direction).all() or np.linalg.norm(direction) < 1e-10:
        return None
    mx, my = min(margin, width/4), min(margin, height/4)
    limits = [(mx, width-1-mx), (my, height-1-my)]
    factors = []
    for i in range(2):
        if abs(direction[i]) > 1e-10:
            boundary = limits[i][1] if direction[i] > 0 else limits[i][0]
            factors.append((boundary-centre[i])/direction[i])
    return centre + min(factors)*direction


def text(view, message, y, color=(255, 255, 255), size=.52):
    cv2.putText(view, message, (12, y), cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(view, message, (12, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)


def draw_point(view, data, native_size, label, color, marker_size):
    uv = data['uv']
    if uv is None:
        return
    scale = np.array([view.shape[1]/native_size[0], view.shape[0]/native_size[1]])
    display_uv = np.asarray(uv)*scale
    if data['status'] == 'inside':
        point = tuple(np.rint(display_uv).astype(int))
        cv2.drawMarker(view, point, (0, 0, 0), cv2.MARKER_CROSS, marker_size, 5)
        cv2.drawMarker(view, point, color, cv2.MARKER_CROSS, marker_size, 2)
        cv2.putText(view, label, (max(5, point[0]-10), max(20, point[1]-18)), cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1, cv2.LINE_AA)
    elif data['status'] == 'outside':
        endpoint = edge_indicator(display_uv, [view.shape[1], view.shape[0]])
        if endpoint is not None:
            direction = display_uv-np.array([view.shape[1]/2, view.shape[0]/2])
            start = endpoint - direction/np.linalg.norm(direction)*35
            a, b = tuple(np.rint(start).astype(int)), tuple(np.rint(endpoint).astype(int))
            cv2.arrowedLine(view, a, b, (0, 0, 0), 6, tipLength=.4)
            cv2.arrowedLine(view, a, b, color, 2, tipLength=.4)


def board_outer_points(board):
    width = board['squares_x']*board['square_m']
    height = board['squares_y']*board['square_m']
    return np.array([[0.,0.,0.], [width,0.,0.], [width,height,0.], [0.,height,0.]])


def wrist_board_projection(G, T_base_wrist, K, native_size, result):
    """No image features: fixed saved board pose + current robot pose only."""
    points = board_outer_points(result['config']['board'])
    B = np.asarray(result['T_base_board'])
    base = points @ B[:3,:3].T + B[:3,3]
    return [dict(point_projection(point,T_base_wrist,K,native_size), corner_id=i,
                 board_xyz_m=points[i].tolist(), base_xyz_m=point.tolist()) for i,point in enumerate(base)]


def draw_board_outline(view, corners, native_size, marker_size):
    scale = np.array([view.shape[1]/native_size[0],view.shape[0]/native_size[1]])
    for i in range(4):
        first,second = corners[i],corners[(i+1)%4]
        if first['uv'] is not None and second['uv'] is not None:
            a,b = np.asarray(first['uv'])*scale,np.asarray(second['uv'])*scale
            if max(np.max(np.abs(a)),np.max(np.abs(b))) < 1e7:
                visible,start,end = cv2.clipLine((0,0,view.shape[1],view.shape[0]),tuple(np.rint(a).astype(int)),tuple(np.rint(b).astype(int)))
                if visible:
                    cv2.line(view,start,end,(0,0,0),4)
                    cv2.line(view,start,end,(255,0,255),2)
        draw_point(view,first,native_size,'B'+str(i),(255,0,255),marker_size)


def draw_axes(view, G, local_origin, T, K, native_size, scale, length):
    start = point_projection((G @ np.r_[local_origin,1.])[:3],T,K,native_size)
    if start['status'] != 'inside':
        return
    for i,color in enumerate([(0,0,255),(0,255,0),(255,100,0)]):
        local = np.asarray(local_origin,float).copy()
        local[i] += length
        end = point_projection((G @ np.r_[local,1.])[:3],T,K,native_size)
        if end['status'] == 'inside':
            cv2.line(view,tuple(np.rint(np.asarray(start['uv'])*scale).astype(int)),
                     tuple(np.rint(np.asarray(end['uv'])*scale).astype(int)),color,2)


def render(image, item, packet, result, key, settings, status):
    G = np.asarray(packet['T_base_ee'], float)
    T = camera_transform(G, result, key)
    K = np.asarray(item['K'])
    native_size = [image.shape[1], image.shape[0]]
    scale = min(1., settings['view']['max_width']/native_size[0], settings['view']['max_height']/native_size[1])
    size = [max(1, int(round(native_size[0]*scale))), max(1, int(round(native_size[1]*scale)))]
    pixels_scale = np.asarray(size)/native_size
    view = cv2.resize(image, tuple(size))
    report = {'image_size': native_size, 'K': item['K'], 'serial': item['serial']}
    if key == result['config']['wrist_camera']:
        # This branch must not call detect_board or display the attached robot
        # origin/TCP. The outline is an independent prediction, not a detector.
        corners = wrist_board_projection(G,T,K,native_size,result)
        report.update(mode='saved_board_outline_without_detection',board_corners=corners,
                      board_detection_used=False,board_pose_source='saved T_base_board; board must stay fixed')
        if settings['view'].get('wrist_show_board_outline',True):
            draw_board_outline(view,corners,native_size,int(settings['view']['marker_size_px']))
        text(view,key,24,(255,0,255))
        text(view,status,48)
        text(view,'B0-B3: predicted OUTER pattern corners | NO marker detection',72,(255,0,255),.47)
        text(view,'Keep board at its calibrated position; paper margins are excluded.',96,size=.47)
        text(view,'Visible predicted corners: '+str(sum(c['status']=='inside' for c in corners))+'/4',120,size=.47)
        text(view,'SPACE: pause/resume | S: save view | Q/ESC: exit',view.shape[0]-15,size=.47)
        return view,report
    if settings['view']['show_board_reprojection']:
        try:
            observed = detect_board(image, K, result['config'])
            predicted = project(observed['points'], np.linalg.inv(T) @ np.asarray(result['T_base_board']), K)
            pixels = np.asarray(observed['pixels'])
            rmse = float(np.sqrt(np.mean(np.sum((predicted-pixels)**2, axis=1))))
            for measured, expected in zip(pixels, predicted):
                cv2.circle(view, tuple(np.rint(measured*pixels_scale).astype(int)), 3, (0,255,0), -1)
                cv2.drawMarker(view, tuple(np.rint(expected*pixels_scale).astype(int)), (255,0,255), cv2.MARKER_CROSS, 8, 1)
            report['board_rmse_px'] = rmse
        except ValueError as exc:
            report['board_error'] = str(exc)
    origin = point_projection(G[:3, 3], T, K, native_size)
    report['robot_origin'] = origin
    report['robot_origin_definition'] = 'Model EEF/flange origin, not gripper contact centre'
    if settings['view'].get('show_robot_origin',True):
        draw_point(view,origin,native_size,'Robot origin',(255,255,0),max(9,int(settings['view']['marker_size_px'])//2))
    offset = settings['view']['tcp_offset_m']
    if offset is not None:
        tcp = point_projection((G @ np.r_[offset, 1.])[:3], T, K, native_size)
        report['tcp'] = tcp
        report['tcp_offset_m'] = list(offset)
        verified = settings['view'].get('tcp_offset_verified',False)
        report['tcp_offset_verified'] = verified
        report['tcp_offset_source'] = settings['view'].get('tcp_offset_source')
        draw_point(view,tcp,native_size,'TCP' if verified else 'TCP (model)',(0,255,255),int(settings['view']['marker_size_px']))
        primary,label = tcp,('GRIPPER TCP' if verified else 'MODEL TCP (not measured)')
    else:
        report['tcp'] = None
        primary,label = origin,'ROBOT ORIGIN (TCP not configured)'
    if settings['view']['show_eef_axes'] and (offset is not None or settings['view'].get('show_robot_origin',True)):
        draw_axes(view,G,[0.,0.,0.] if offset is None else offset,T,K,native_size,pixels_scale,settings['view']['axis_length_m'])
    text(view, key, 24, (0,255,255))
    text(view, status, 48)
    uv_text = 'unavailable' if primary['uv'] is None else f"({primary['uv'][0]:.1f}, {primary['uv'][1]:.1f}) px"
    text(view,f"{label} {primary['status'].upper()} | UV {uv_text}",72,(0,255,255),.47)
    text(view,'Robot origin base XYZ [m]: '+', '.join(f'{v:.3f}' for v in G[:3,3]),96)
    board = (f"Board RMSE {report['board_rmse_px']:.2f}px (valid while board stays fixed)"
             if 'board_rmse_px' in report else 'Board unavailable / overlay disabled')
    text(view, board, 120, (255,0,255), .47)
    text(view, 'SPACE: pause/resume | S: save view | Q/ESC: exit', view.shape[0]-15, size=.47)
    return view, report
