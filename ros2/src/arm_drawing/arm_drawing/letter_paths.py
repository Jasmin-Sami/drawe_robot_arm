import math


def get_letter_strokes(letter, width=35.0, height=50.0):
    """
    Generate drawing strokes for a letter.

    Args:
        letter: Letter to generate (M, O, K, A, J).
        width: Letter width in millimeters.
        height: Letter height in millimeters.

    Returns:
        A list of strokes.
        Each stroke is a list of (x, y) points in millimeters.
    """

    letter = letter.upper()

    if width <= 0 or height <= 0:
        raise ValueError("Width and height must be positive.")

    # ==========================================
    # LETTER M
    # ==========================================
    if letter == 'M':

        return [
            [
                (0.0, 0.0),
                (0.0, height),
                (width * 0.50, height * 0.62),
                (width, height),
                (width, 0.0)
            ]
        ]

    # ==========================================
    # LETTER O
    # ==========================================
    elif letter == 'O':

        points = []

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

        return [points]

    # ==========================================
    # LETTER K
    # ==========================================
    elif letter == 'K':

        middle_y = height * 0.50

        return [

            # Main vertical line
            [
                (0.0, 0.0),
                (0.0, height)
            ],

            # Upper diagonal
            [
                (0.0, middle_y),
                (width * 0.72, height * 0.88)
            ],

            # Lower diagonal
            [
                (0.0, middle_y),
                (width * 0.72, height * 0.12)
            ]

        ]

    # ==========================================
    # LETTER A
    # ==========================================
    elif letter == 'A':

        return [

            # Two main diagonal lines
            [
                (0.0, 0.0),
                (width / 2.0, height),
                (width, 0.0)
            ],

            # Wider horizontal bar
            [
                (width * 0.15, height * 0.40),
                (width * 0.85, height * 0.40)
            ]

        ]

    # ==========================================
    # LETTER J
    # ==========================================
    elif letter == 'J':

        # Top horizontal line
        top_stroke = [
            (width * 0.20, height),
            (width, height)
        ]

        # Smooth J hook using a cubic Bezier curve
        #
        # The vertical stem starts at the top-right
        # and continues downward before curving left.
        
        p0 = (width, height)
        p1 = (width, height * 0.25)
        p2 = (width * 0.80, 0.0)
        p3 = (width * 0.35, height * 0.08)

        points = []

        number_of_points = 60

        for i in range(number_of_points + 1):

            t = i / number_of_points

            one_minus_t = 1.0 - t

            x = (
                one_minus_t**3 * p0[0]
                + 3 * one_minus_t**2 * t * p1[0]
                + 3 * one_minus_t * t**2 * p2[0]
                + t**3 * p3[0]
            )

            y = (
                one_minus_t**3 * p0[1]
                + 3 * one_minus_t**2 * t * p1[1]
                + 3 * one_minus_t * t**2 * p2[1]
                + t**3 * p3[1]
            )

            points.append((x, y))

        return [top_stroke, points]

    else:

        raise ValueError(f"Unsupported letter: {letter}")


def build_execution_sequence(strokes):
    """
    Convert letter strokes into an ordered drawing sequence.

    Each stroke is a list of (x, y) points in millimeters.

    Returns:
        A list of actions for the robot.
    """

    sequence = []

    for stroke_index, stroke in enumerate(strokes):

        if len(stroke) < 2:
            raise ValueError(
                f"Stroke {stroke_index + 1} must contain at least 2 points."
            )

        # Move to the beginning of the stroke while the pen is raised.
        sequence.append({
            'action': 'MOVE_TO_START',
            'point': stroke[0]
        })

        # Lower the pen onto the paper.
        sequence.append({
            'action': 'PEN_DOWN'
        })

        # Draw from the second point to the end of the stroke.
        sequence.append({
            'action': 'DRAW',
            'points': stroke[1:]
        })

        # Raise the pen before moving to another stroke.
        sequence.append({
            'action': 'PEN_UP'
        })

    return sequence