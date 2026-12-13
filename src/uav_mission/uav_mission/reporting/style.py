SERIES_COLORS = ("#257de0", "#f47230", "#00b894")
TEXT_PRIMARY = "#191919"
TEXT_SECONDARY = "#666666"
GRID_COLOR = "#e4e4e4"
STATE_SHADE = "#d9d9d9"


def style_axes(axes) -> None:
    axes.grid(axis="y", color=GRID_COLOR, linewidth=0.8)
    axes.set_axisbelow(True)
    for side in ("top", "right"):
        axes.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        axes.spines[side].set_color(TEXT_SECONDARY)
    axes.tick_params(colors=TEXT_SECONDARY, labelcolor=TEXT_PRIMARY)
