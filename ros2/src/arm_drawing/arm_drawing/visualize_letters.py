import matplotlib.pyplot as plt

from letter_paths import get_letter_strokes


WIDTH = 30.0
HEIGHT = 40.0

LETTERS = ['M', 'J', 'A', 'O', 'K']


fig, axes = plt.subplots(2, 3, figsize=(13, 9))

axes = axes.flatten()

for index, letter in enumerate(LETTERS):

    ax = axes[index]

    strokes = get_letter_strokes(
        letter,
        width=WIDTH,
        height=HEIGHT
    )

    for stroke in strokes:

        x_values = [point[0] for point in stroke]
        y_values = [point[1] for point in stroke]

        ax.plot(
            x_values,
            y_values,
            marker='.',
            markersize=3,
            linewidth=2
        )

    ax.set_title(
        f"Letter {letter} ({WIDTH:.0f} x {HEIGHT:.0f} mm)"
    )

    ax.set_xlim(-5, WIDTH + 5)
    ax.set_ylim(-5, HEIGHT + 5)

    ax.set_aspect('equal')

    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")

    ax.grid(True)

axes[-1].axis('off')

plt.tight_layout()

plt.show()