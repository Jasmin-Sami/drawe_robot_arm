import math


# ======================================================
# ACCURACY & BACKLASH TUNING
# ======================================================

BACKLASH_X_MM = 4.0
BACKLASH_Y_MM = 5.0
SMOOTH_SCALE_MM = 0.5

# Keep False so K stays identical to the original 6-point stroke
APPLY_DWELLS_TO_K = False
APPLY_BACKLASH_TO_K = False

# Pause at sharp corners (each repeat adds ~0.05 s via trajectory_drawer's min dt)
CORNER_DWELL_STEPS = 2
CORNER_ANGLE_DEG = 45.0

# Extra angle past 2*pi so O closes cleanly despite backlash (~20 degrees)
O_OVERLAP_RAD = 0.35

# Extra length (mm) added to the end of A's crossbar toward the left leg
A_CROSSBAR_EXTEND_MM = 12.0


# ======================================================
# BACKLASH & CORNER HELPERS
# ======================================================

def add_corner_dwells(points, angle_threshold_deg=CORNER_ANGLE_DEG, dwell_steps=CORNER_DWELL_STEPS):
    """Repeat sharp corners so servos settle before changing direction."""
    if dwell_steps <= 0 or len(points) < 3:
        return list(points)

    result = []
    for i, point in enumerate(points):
        result.append(point)
        if 0 < i < len(points) - 1:
            v1x = points[i][0] - points[i - 1][0]
            v1y = points[i][1] - points[i - 1][1]
            v2x = points[i + 1][0] - points[i][0]
            v2y = points[i + 1][1] - points[i][1]

            len1 = math.hypot(v1x, v1y)
            len2 = math.hypot(v2x, v2y)
            if len1 < 1e-6 or len2 < 1e-6:
                continue

            cos_angle = (v1x * v2x + v1y * v2y) / (len1 * len2)
            cos_angle = max(-1.0, min(1.0, cos_angle))
            turn_deg = math.degrees(math.acos(cos_angle))

            if turn_deg >= angle_threshold_deg:
                result.extend([point] * dwell_steps)

    return result


def apply_backlash_compensation(
    points,
    backlash_x_mm=BACKLASH_X_MM,
    backlash_y_mm=BACKLASH_Y_MM,
    min_move_mm=0.05,
    smooth=False,
    smooth_scale_mm=SMOOTH_SCALE_MM,
):
    """Preload gear/horn deadband by offsetting points along travel direction."""
    if not points or (backlash_x_mm == 0.0 and backlash_y_mm == 0.0):
        return list(points)

    half_x = backlash_x_mm / 2.0
    half_y = backlash_y_mm / 2.0

    if smooth:
        dir_x = 0.0
        dir_y = 0.0
        for p0, p1 in zip(points[:-1], points[1:]):
            sdx = p1[0] - p0[0]
            sdy = p1[1] - p0[1]
            if math.hypot(sdx, sdy) > min_move_mm:
                dir_x = math.tanh(sdx / smooth_scale_mm)
                dir_y = math.tanh(sdy / smooth_scale_mm)
                break

        compensated = [(points[0][0] + dir_x * half_x, points[0][1] + dir_y * half_y)]
        prev_x, prev_y = points[0]
        for x, y in points[1:]:
            dx = x - prev_x
            dy = y - prev_y
            if math.hypot(dx, dy) > min_move_mm:
                dir_x = math.tanh(dx / smooth_scale_mm)
                dir_y = math.tanh(dy / smooth_scale_mm)
            compensated.append((x + dir_x * half_x, y + dir_y * half_y))
            prev_x, prev_y = x, y
        return compensated

    dir_x = 0.0
    dir_y = 0.0
    prev_x, prev_y = 0.0, 0.0
    compensated = []

    for x, y in points:
        dx = x - prev_x
        dy = y - prev_y

        if abs(dx) > min_move_mm:
            dir_x = 1.0 if dx > 0.0 else -1.0
        if abs(dy) > min_move_mm:
            dir_y = 1.0 if dy > 0.0 else -1.0

        compensated.append((x + dir_x * half_x, y + dir_y * half_y))
        prev_x, prev_y = x, y

    return compensated


# ======================================================
# LETTER GEOMETRY
# ======================================================

def get_letter_strokes(letter, width=60.0, height=100.0):
    letter = letter.upper()

    if width <= 0 or height <= 0:
        raise ValueError("Width and height must be positive.")

    points = []

    # ==========================================
    # LETTER M
    # ==========================================
    if letter == 'M':
        points = [
            (0.0, 0.0),
            (0.0, height),
            (width * 0.50, height * 0.50),
            (width, height),
            (width, 0.0),
        ]

    # ==========================================
    # LETTER O
    # ==========================================
    elif letter == 'O':
        center_x = width / 2.0
        center_y = height / 2.0
        radius_x = width / 2.0
        radius_y = height / 2.0

        number_of_points = 64
        start_angle = math.pi / 2.0
        total_angle = 2.0 * math.pi + O_OVERLAP_RAD

        for i in range(number_of_points + 1):
            angle = start_angle + total_angle * i / number_of_points
            x = center_x + radius_x * math.cos(angle)
            y = center_y + radius_y * math.sin(angle)
            points.append((x, y))

    # ==========================================
    # LETTER K (ORIGINAL 6-POINT SINGLE STROKE)
    # ==========================================
    elif letter == 'K':
        points = [
            (0.0, 100.0),   # 2: (-0.250, -0.030)
            (0.0, 0.0),     # 3: (-0.150, -0.030)
            (0.0, 50.0),    # 4: (-0.200, -0.030)
            (60.0, 100.0),  # 5: (-0.250,  0.030)
            (0.0, 50.0),    # 6: (-0.200, -0.030)
            (60.0, 0.0),    # 7: (-0.150,  0.030)
        ]

    # ==========================================
    # LETTER A
    # ==========================================
    elif letter == 'A':
        cross_y = height * 0.42

        left_cross = (
            width * 0.50 * (cross_y / height) - A_CROSSBAR_EXTEND_MM,
            cross_y,
        )
        right_cross = (
            width * (1.0 - 0.50 * (cross_y / height)),
            cross_y,
        )

        points = [
            (0.0, 0.0),
            (width * 0.50, height),
            (width, 0.0),
            right_cross,
            left_cross,
        ]

    # ==========================================
    # LETTER J
    # ==========================================
    elif letter == 'J':
        stem_bottom = height * 0.38

        points = [
            (width * 0.20, height),
            (width, height),
            (width, stem_bottom),
        ]

        center_x = width * 0.50
        center_y = stem_bottom
        radius_x = width * 0.50
        radius_y = stem_bottom
        end_angle = -1.05 * math.pi
        number_of_points = 36

        for i in range(1, number_of_points + 1):
            angle = end_angle * i / number_of_points
            x = center_x + radius_x * math.cos(angle)
            y = center_y + radius_y * math.sin(angle)
            points.append((x, y))

    else:
        raise ValueError(f"Unsupported letter: {letter}")

    if letter != 'K' or APPLY_DWELLS_TO_K:
        points = add_corner_dwells(points)

    if letter != 'K' or APPLY_BACKLASH_TO_K:
        points = apply_backlash_compensation(
            points,
            smooth=(letter in ('O', 'J')),
        )

    return [points]


def build_execution_sequence(strokes):
    """
    Execute the entire letter as one continuous stroke.

    Pen DOWN once at the beginning.
    Pen UP once at the end.
    """
    if not strokes:
        return []

    if len(strokes) != 1:
        raise ValueError("Letter must contain exactly one continuous stroke.")

    stroke = strokes[0]

    if len(stroke) < 2:
        raise ValueError("Stroke must contain at least 2 points.")

    return [
        {'action': 'MOVE_TO_START', 'point': stroke[0]},
        {'action': 'PEN_DOWN'},
        {'action': 'DRAW', 'points': stroke[1:]},
        {'action': 'PEN_UP'},
    ]