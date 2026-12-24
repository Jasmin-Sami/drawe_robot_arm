import math


def get_letter_strokes(letter, width=35.0, height=50.0):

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
            (width * 0.50, height * 0.68),
            (width, height),
            (width, 0.0)
        ]

    # ==========================================
    # LETTER O
    # ==========================================
    elif letter == 'O':

        center_x = width / 2.0
        center_y = height / 2.0

        radius_x = width / 2.0
        radius_y = height / 2.0

        number_of_points = 60

        for i in range(number_of_points + 1):

            angle = 2.0 * math.pi * i / number_of_points

            x = center_x + radius_x * math.cos(angle)
            y = center_y + radius_y * math.sin(angle)

            points.append((x, y))

    # ==========================================
    # LETTER K
    # ==========================================
    elif letter == 'K':

        # middle = (0.0, height * 0.50)

        # points = [
        #     # Vertical line: bottom to top
        #     (0.0, 0.0),
        #     (0.0, height),

        #     # Return along the same vertical line
        #     middle,

        #     # Upper diagonal
        #     (width * 0.68, height * 0.88),

        #     # Return to the same middle junction
        #     middle,

        #     # Lower diagonal
        #     (width * 0.68, height * 0.12)
        # ]
        #
        points = [
            (0.0, 100.0),   # 2: (-0.250, -0.030)
            (0.0, 0.0),     # 3: (-0.150, -0.030)
            (0.0, 50.0),    # 4: (-0.200, -0.030)
            (60.0, 100.0),  # 5: (-0.250,  0.030)
            (0.0, 50.0),    # 6: (-0.030,  0.030)
            (60.0, 0.0),    # 7: (-0.150,  0.030)
        ]

    # ==========================================
    # LETTER A
    # ==========================================
    elif letter == 'A':

        cross_y = height * 0.42

        left_cross = (
            width * cross_y / height,
            cross_y
        )

        right_cross = (
            width * (1.0 - cross_y / height),
            cross_y
        )

        points = [
            # Left leg: bottom to top
            (0.0, 0.0),
            (width * 0.50, height),

            # Right leg: top to bottom
            (width, 0.0),

            # Return along the right leg to the crossbar
            right_cross,

            # Draw the crossbar
            left_cross
        ]

    # ==========================================
    # LETTER J
    # ==========================================
    elif letter == 'J':

        # Top line starts at the left and ends at the right.
        points = [
            (width * 0.20, height),
            (width, height)
        ]

        # Vertical stem
        stem_bottom = height * 0.30

        points.append((width, stem_bottom))

        # Smooth hook using cubic Bezier curve.
        # The curve begins vertically and gradually
        # bends toward the left.

        p0 = (width, stem_bottom)

        p1 = (width, height * 0.05)

        p2 = (width * 0.78, 0.0)

        p3 = (width * 0.35, height * 0.10)

        number_of_points = 60

        for i in range(1, number_of_points + 1):

            t = i / number_of_points
            u = 1.0 - t

            x = (
                u**3 * p0[0]
                + 3 * u**2 * t * p1[0]
                + 3 * u * t**2 * p2[0]
                + t**3 * p3[0]
            )

            y = (
                u**3 * p0[1]
                + 3 * u**2 * t * p1[1]
                + 3 * u * t**2 * p2[1]
                + t**3 * p3[1]
            )

            points.append((x, y))

    else:

        raise ValueError(f"Unsupported letter: {letter}")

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
        raise ValueError(
            "Letter must contain exactly one continuous stroke."
        )

    stroke = strokes[0]

    if len(stroke) < 2:
        raise ValueError("Stroke must contain at least 2 points.")

    sequence = [
        {
            'action': 'MOVE_TO_START',
            'point': stroke[0]
        },
        {
            'action': 'PEN_DOWN'
        },
        {
            'action': 'DRAW',
            'points': stroke[1:]
        },
        {
            'action': 'PEN_UP'
        }
    ]

    return sequence