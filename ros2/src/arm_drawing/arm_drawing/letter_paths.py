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

    if letter == 'M':
        return [
            [
                (0.0, 0.0),
                (0.0, height),
                (width / 2.0, height * 0.55),
                (width, height),
                (width, 0.0)
            ]
        ]

    elif letter == 'O':
        points = []

        center_x = width / 2.0
        center_y = height / 2.0

        radius_x = width / 2.0
        radius_y = height / 2.0

        number_of_points = 40

        for i in range(number_of_points + 1):
            angle = 2.0 * math.pi * i / number_of_points

            x = center_x + radius_x * math.cos(angle)
            y = center_y + radius_y * math.sin(angle)

            points.append((x, y))

        return [points]

    elif letter == 'K':
        return [
            [
                (0.0, 0.0),
                (0.0, height)
            ],
            [
                (0.0, height / 2.0),
                (width, height)
            ],
            [
                (0.0, height / 2.0),
                (width, 0.0)
            ]
        ]

    elif letter == 'A':
        return [
            [
                (0.0, 0.0),
                (width / 2.0, height),
                (width, 0.0)
            ],
            [
                (width * 0.2, height * 0.4),
                (width * 0.8, height * 0.4)
            ]
        ]

    elif letter == 'J':
        # Stroke 1: Top horizontal line
        top_stroke = [
            (0.0, height),
            (width, height)
        ]

        # Stroke 2: Vertical stem that continues into a rounded hook
        stem_x = width * 0.68

        radius_x = width * 0.25
        radius_y = height * 0.25

        center_x = stem_x - radius_x
        center_y = radius_y

        points = [
            (stem_x, height),
            (stem_x, center_y)
        ]

        # Elliptical arc: starts at the stem, goes under the letter and
        # ends going up on the left side (200 degrees of rotation).
        number_of_points = 40
        sweep = math.radians(200)

        for i in range(1, number_of_points + 1):
            angle = -sweep * i / number_of_points

            x = center_x + radius_x * math.cos(angle)
            y = center_y + radius_y * math.sin(angle)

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