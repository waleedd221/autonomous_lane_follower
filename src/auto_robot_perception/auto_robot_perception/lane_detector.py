"""
Lane detection core (no ROS here, so it can be tested on plain images).

Pipeline:
  1. Bird's-eye view (BEV): warp the camera image onto the floor plane
     using a homography built from the camera height, tilt and FOV.
  2. Threshold: morphological black-hat keeps narrow dark strips (tape) and drops wide
     dark patches and shadows. The contrast needed is relative to the floor brightness.
  3. Clean: morphological opening along the road removes marks that are not elongated.
  4. Find lines: column histogram -> peaks -> least-squares line fit per peak.
     Only keep what looks like tape: long, straight, narrow and without big holes.
  5. Lane: pick the best parallel pair, one lane width apart, around the robot
     (or, without a pair, the best single line + known lane width).
  6. Outputs (robot frame, metres / radians):
       offset        > 0 means the robot is LEFT of the lane centre
       heading_error > 0 means the robot is rotated LEFT (CCW) relative to the lane
       lane_index    0 = right lane, 1 = left lane (tracked over time)

Frames: X forward, Y left, origin on the floor under base_link (rear axle centre).
"""
import math
import numpy as np
import cv2


class LaneDetector:

    def __init__(self,
                 img_w=640, img_h=480, hfov=1.2,
                 cam_x=0.18, cam_height=0.20, cam_pitch=0.6,
                 bev_x_min=0.30, bev_x_max=1.00, bev_y_half=0.50, bev_res=0.005,
                 lane_width=0.40, dark_thresh=90, adaptive_c=25,
                 min_line_pixels=60, initial_lane=0, num_lanes=2,
                 min_contrast=0.15, max_line_width=0.045, min_line_length=0.25):
        self.lane_width = lane_width
        self.lane_index = initial_lane      # tracked over time (0 = right lane)
        self.num_lanes = num_lanes
        self._prev_offset = None
        self.dark_thresh = dark_thresh
        self.adaptive_c = adaptive_c
        self.min_line_pixels = min_line_pixels
        self.min_contrast = min_contrast        # tape vs floor, x floor brightness
        self.max_line_width = max_line_width    # m, wider dark patches are not tape
        self.min_line_length = min_line_length  # m, to accept a lane that was not seen before
        self._pieces = []                       # line pieces (3.5 cm) at -30, -15 ... 30 deg
        for deg in (-30, -15, 0, 15, 30):
            piece, dx = np.zeros((7, 7), np.uint8), int(round(3 * math.tan(math.radians(deg))))
            cv2.line(piece, (3 - dx, 0), (3 + dx, 6), 1)
            self._pieces.append(piece)
        self._tracking = False                  # lane seen in the previous frame

        self.x_min, self.x_max = bev_x_min, bev_x_max
        self.y_half, self.res = bev_y_half, bev_res
        self.bev_w = int(round(2 * bev_y_half / bev_res))          # columns  <-> Y
        self.bev_h = int(round((bev_x_max - bev_x_min) / bev_res))  # rows     <-> X

        self.set_camera(img_w, img_h, hfov, None, cam_x, cam_height, cam_pitch)

    # ------------------------------------------------------------------ camera / BEV
    def set_camera(self, img_w, img_h, hfov, K, cam_x, cam_height, cam_pitch):
        """Build the image -> bird's-eye homography. K (3x3) overrides hfov if given."""
        if K is not None:
            fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
        else:
            fx = fy = (img_w / 2.0) / math.tan(hfov / 2.0)
            cx, cy = img_w / 2.0, img_h / 2.0
        self.img_size = (img_w, img_h)
        self.cam_x = cam_x

        # 4 floor points (corners of the BEV area) -> where they appear in the image
        ground = [(self.x_max, self.y_half), (self.x_max, -self.y_half),
                  (self.x_min, -self.y_half), (self.x_min, self.y_half)]
        src = [self._project(X, Y, fx, fy, cx, cy, cam_x, cam_height, cam_pitch)
               for X, Y in ground]
        dst = [self._ground_to_bev(X, Y) for X, Y in ground]
        self.M = cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))

    @staticmethod
    def _project(X, Y, fx, fy, cx, cy, cam_x, h, pitch):
        """Pinhole projection of a floor point (Z=0) into pixel (u, v)."""
        dx, dz = X - cam_x, -h
        xc = -Y                                                   # optical x = right
        yc = -(dx * math.sin(pitch) + dz * math.cos(pitch))       # optical y = down
        zc = dx * math.cos(pitch) - dz * math.sin(pitch)          # optical z = forward
        return (fx * xc / zc + cx, fy * yc / zc + cy)

    def _ground_to_bev(self, X, Y):
        return ((self.y_half - Y) / self.res, (self.x_max - X) / self.res)

    def _bev_to_ground(self, col, row):
        return (self.x_max - row * self.res, self.y_half - col * self.res)

    # ------------------------------------------------------------------ main entry
    def process(self, bgr):
        """Returns dict with offset, heading_error, lane_index, detected, lines, debug images."""
        bev = cv2.warpPerspective(bgr, self.M, (self.bev_w, self.bev_h),
                                  flags=cv2.INTER_LINEAR, borderValue=(255, 255, 255))
        mask = self._threshold(bev)
        lines = self._find_lines(mask)
        result = self._lane_from_lines(lines)
        self._tracking = result['detected']
        result['bev'] = bev
        result['mask'] = mask
        result['lines'] = lines
        return result

    # ------------------------------------------------------------------ steps
    def _threshold(self, bev):
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        # Smooth along the road only: tape is just 2-4 pixels wide here.
        gray = cv2.GaussianBlur(gray, (3, 7), 0)
        floor = gray[gray < 250]                # white = outside the camera image
        needed = self.adaptive_c
        if floor.size:
            level = float(np.median(floor))
            needed = max(needed, self.min_contrast * level)
            # Cut off reflections, or the normal floor beside them would look dark.
            gray = np.minimum(gray, np.uint8(min(255.0, 1.1 * level)))
        # Black-hat across the road: how much darker than the floor on BOTH sides. Zero
        # for dark areas wider than the kernel (stains, shadows, dark tiles).
        width = int(round(2.0 * self.max_line_width / self.res)) | 1
        contrast = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, np.ones((1, width), np.uint8))
        self._strong = contrast > 2.0 * needed  # used to tell tape from tile joints
        # AND absolutely dark (rejects grey floor texture)
        mask = np.uint8((contrast > needed) & (gray <= self.dark_thresh)) * 255
        # Opening with short line pieces along the road, for a straight or turned robot
        opened = np.zeros_like(mask)
        for piece in self._pieces:
            opened |= cv2.morphologyEx(mask, cv2.MORPH_OPEN, piece)
        return opened

    def _find_lines(self, mask):
        """Column histogram -> peaks -> fit Y = m*X + c (metres) for each line."""
        hist = np.sum(mask > 0, axis=0).astype(np.float32)
        hist = np.convolve(hist, np.ones(5) / 5.0, mode='same')
        # Only skip the peak itself: a dark patch must not hide the tapes next to it.
        min_sep = int(0.05 / self.res)
        half_win = int(0.04 / self.res)         # +-4 cm search band around a peak

        peaks = []
        h = hist.copy()
        while len(peaks) < 12:
            col = int(np.argmax(h))
            if h[col] < 3:
                break
            peaks.append(col)
            h[max(0, col - min_sep):col + min_sep] = 0

        rows, cols = np.nonzero(mask)
        allX, allY = self._bev_to_ground(cols, rows)
        mid = 0.5 * (self.x_min + self.x_max)
        lines = []
        for col in peaks:
            sel = np.abs(cols - col) <= half_win
            if np.count_nonzero(sel) < self.min_line_pixels:
                continue
            X, Y = self._bev_to_ground(cols[sel], rows[sel])
            if np.ptp(X) < 0.10:                # must extend along the road
                continue
            m, c = np.polyfit(X, Y, 1)          # Y = m*X + c
            # The search band only holds a piece of a tilted line: refit on the whole line.
            for _ in range(2):
                sel = np.abs(allY - (m * allX + c)) <= 0.03 * math.hypot(1.0, m)
                X, Y = allX[sel], allY[sel]
                if X.size < self.min_line_pixels or np.ptp(X) < 0.10:
                    break
                m, c = np.polyfit(X, Y, 1)
            if X.size < self.min_line_pixels or np.ptp(X) < 0.10:
                continue
            if any(abs((m - ln['m']) * mid + c - ln['c']) < 0.10 for ln in lines):
                continue                        # same line found from another peak
            if not self._looks_like_tape(X, Y, m, c, rows[sel], cols[sel]):
                continue
            lines.append({'m': float(m), 'c': float(c), 'n': int(np.count_nonzero(sel)),
                          'rows': int(np.unique(rows[sel]).size)})
        lines.sort(key=lambda l: l['c'])        # right (negative Y) -> left
        return lines

    def _looks_like_tape(self, X, Y, m, c, rows, cols):
        """Reject dark floor patches: tape is long, straight, narrow and continuous."""
        # While following, a short piece is enough (e.g. the end of the track).
        if not self._tracking and np.ptp(X) * math.hypot(1.0, m) < self.min_line_length:
            return False
        # Tape fades with distance but part of it is clearly dark; tile joints and floor
        # texture never are. Floor texture is smeared into streaks pointing away from the
        # camera, so a line through the camera needs much more proof.
        strong = np.unique(rows[self._strong[rows, cols]]).size * self.res
        streak = abs(m * self.cam_x + c) < 0.04
        if strong < (0.15 if streak else 0.05):
            return False
        per_row = np.bincount(rows - rows.min())
        filled = per_row[per_row > 0]
        if filled.size < 0.6 * per_row.size:                      # big holes
            return False
        across = math.cos(math.atan(m))                           # row width -> tape width
        if np.median(filled) * self.res * across > self.max_line_width:
            return False
        spread = float(np.std(Y - (m * X + c))) * across          # tape of width w: 0.29 w
        return spread < 0.4 * self.max_line_width

    def _lane_from_lines(self, lines):
        out = {'detected': False, 'offset': 0.0, 'heading_error': 0.0,
               'lane_index': self.lane_index, 'num_lines': len(lines), 'center_c': None}
        if not lines:
            return out
        W = self.lane_width
        right = [l for l in lines if l['c'] < 0]   # lines to the robot's right
        left = [l for l in lines if l['c'] >= 0]   # lines to the robot's left

        # Best pair: parallel, about a lane width apart, with the longest lines.
        best, r, l = 0.0, None, None
        for a in right:
            for b in left:
                turn = abs(math.atan(a['m']) - math.atan(b['m'])) / math.radians(12)
                gap = abs((b['c'] - a['c']) * math.cos(math.atan(0.5 * (a['m'] + b['m']))) - W) / 0.10
                score = (a['rows'] + b['rows']) * (1.0 - 0.5 * turn - 0.5 * gap)
                if turn < 1.0 and gap < 1.0 and score > best:
                    best, r, l = score, a, b
        if r is None:                              # no pair: the longest single line
            one = max(lines, key=lambda x: x['rows'])
            r, l = (one, None) if one['c'] < 0 else (None, one)

        if r and l:
            center_c = 0.5 * (l['c'] + r['c'])
            m = 0.5 * (l['m'] + r['m'])
        elif r:
            center_c, m = r['c'] + W / 2, r['m']   # only the right line
        else:
            center_c, m = l['c'] - W / 2, l['m']   # only the left line

        heading = -math.atan(m)
        out.update(detected=True, center_c=center_c, center_m=m,
                   heading_error=heading,
                   offset=-center_c * math.cos(heading))

        # Which lane? The camera usually can't see the other lane's outer tape,
        # so track it over time: when the robot crosses a tape, the measured
        # offset jumps by about one lane width (+0.2 -> -0.2 when moving left).
        off = out['offset']
        if self._prev_offset is not None:
            jump = off - self._prev_offset
            if jump < -0.6 * W:
                self.lane_index = min(self.num_lanes - 1, self.lane_index + 1)
            elif jump > 0.6 * W:
                self.lane_index = max(0, self.lane_index - 1)
        self._prev_offset = off

        # If another lane's tape IS visible, use it to correct the tracked value.
        right_edge, left_edge = center_c - W / 2, center_c + W / 2
        has_lane_left = any(abs(x['c'] - (left_edge + W)) < 0.10 for x in lines)
        has_lane_right = any(abs(x['c'] - (right_edge - W)) < 0.10 for x in lines)
        if self.num_lanes == 2 and has_lane_left != has_lane_right:
            self.lane_index = 0 if has_lane_left else 1
        out['lane_index'] = self.lane_index
        return out

    def reset_lane(self, index):
        self.lane_index = index
        self._prev_offset = None

    # ------------------------------------------------------------------ debug view
    def debug_image(self, result):
        """Bird's-eye view with mask in red, fitted lines in green, lane centre in blue."""
        vis = result['bev'].copy()
        vis[result['mask'] > 0] = (0, 0, 255)
        rows = np.array([0, self.bev_h - 1])
        X = self.x_max - rows * self.res
        for ln in result['lines']:
            Y = ln['m'] * X + ln['c']
            p = [tuple(int(v) for v in self._ground_to_bev(x, y)) for x, y in zip(X, Y)]
            cv2.line(vis, p[0], p[1], (0, 200, 0), 2)
        if result['detected']:
            Y = result['center_m'] * X + result['center_c']
            p = [tuple(int(v) for v in self._ground_to_bev(x, y)) for x, y in zip(X, Y)]
            cv2.line(vis, p[0], p[1], (255, 0, 0), 2)
        # robot heading reference (straight ahead)
        cv2.line(vis, (self.bev_w // 2, 0), (self.bev_w // 2, self.bev_h), (128, 128, 128), 1)
        vis = cv2.resize(vis, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        txt = (f"off={result['offset']:+.3f}m  hdg={math.degrees(result['heading_error']):+.1f}deg"
               f"  lane={result['lane_index']}  lines={result['num_lines']}")
        cv2.putText(vis, txt, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
        cv2.putText(vis, txt, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return vis
