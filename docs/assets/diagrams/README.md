# Diagrams

The diagrams are made with [draw.io](https://www.drawio.com/).

| File | What it is |
| --- | --- |
| `charts.py` | What each diagram shows. Edit this |
| `build.py` | Makes the `.drawio` files and the images |
| `*.drawio` | Open in draw.io to view or copy. A rebuild replaces them |
| `*.png` | The images used in the docs |
| `speed_chart.py` | Draws `decision-speed.png` |

Rebuild everything, or name one diagram:

```bash
DRAWIO="drawio --no-sandbox" docs/assets/diagrams/build.py system
```
