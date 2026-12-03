# Diagrams

These diagrams are drawn with [draw.io](https://www.drawio.com/). Every box is placed by hand and every line is straight.

| File | What it is |
| --- | --- |
| `charts.py` | What each diagram shows. Edit this. |
| `build.py` | Makes the `.drawio` files and the images. |
| `*.drawio` | Open these in draw.io to look at or copy a diagram. A rebuild replaces them. |
| `*.png` | The images used in the docs. |
| `speed_chart.py` | Draws `decision-speed.png`. |

Rebuild everything, or name one diagram:

```bash
DRAWIO="drawio --no-sandbox" docs/assets/diagrams/build.py system
```
