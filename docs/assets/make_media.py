#!/usr/bin/env python3
"""Rebuild the images in docs/assets/media from recorded simulation runs.

The inputs under logs/ and output/ are git-ignored: they exist only on the
machine that flew the runs. On a fresh clone this script therefore stops with a
list of the missing inputs. The committed files in docs/assets/media are the
result. Edits are limited to crop, resize, compression, GIF palette reduction
and labels; brightness is never changed.

Usage (from anywhere):  .venv/bin/python docs/assets/make_media.py
Needs Pillow and matplotlib. Starts no simulator and downloads nothing.
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/assets/media"

AIRSIM_FRAMES = ROOT / "logs/review/20261024T072006_house_orbit_regression/frames"
AIRSIM_EVENTS = ROOT / "logs/episodes/20261024T072007_f9fcd4edbab9/events.jsonl"
GAZEBO_FRAMES = ROOT / "output/phase1-hardening-20261019/v3-acceptance/camera"
GAZEBO_EVENTS = ROOT / "logs/episodes/20261019T201435_e02585b65855/events.jsonl"
FLIGHT_EVENTS = ROOT / "logs/episodes/20261118T042512_11db69c9e184/events.jsonl"
CHASE = ROOT / "docs/simulation/images/icarus7-blocks-chase.png"  # tracked by git

INPUTS = [AIRSIM_FRAMES, AIRSIM_EVENTS, GAZEBO_FRAMES, GAZEBO_EVENTS, FLIGHT_EVENTS, CHASE]

BLUE, ORANGE, GREEN, VIOLET = "#2a78d6", "#eb6834", "#1baf7a", "#4a3aa7"
INK, MUTED, GRID, SURFACE = "#1f1f1e", "#62615c", "#e4e3de", "#fcfcfb"


def check_inputs():
    missing = [str(p.relative_to(ROOT)) for p in INPUTS if not p.exists()]
    if missing:
        sys.exit(
            "Cannot rebuild the media: these inputs are missing.\n  "
            + "\n  ".join(missing)
            + "\nlogs/ and output/ are git-ignored and exist only on the machine that recorded them."
        )
    try:
        import matplotlib  # noqa: F401
        import PIL  # noqa: F401
    except ImportError as error:
        sys.exit(f"Cannot rebuild the media: {error}. Use .venv/bin/python with Pillow and matplotlib.")


def events(path):
    return [json.loads(line) for line in path.open()]


def airsim_frames():
    """[(unix seconds, path)]; the recorder put the capture second in the name."""
    return [(int(p.stem.split("_")[-1]), p) for p in sorted(AIRSIM_FRAMES.glob("frame_*.jpg"))]


def gazebo_frames():
    return [(int(p.name.split("-")[0]) / 1000, p) for p in sorted(GAZEBO_FRAMES.glob("*-forward.png"))]


def completed_orbit(path):
    start = None
    for e in events(path):
        p = e["payload"]
        if e["kind"] == "action_status" and p["type"] == "ACTION_TYPE_ORBIT":
            if p["state"] == "ACTION_STATE_EXECUTING":
                start = e["unix_ms"] / 1000
            elif p["state"] == "ACTION_STATE_SUCCEEDED":
                return start, e["unix_ms"] / 1000
    sys.exit(f"No completed orbit in {path}")


def orbit_gif(name, frames, window, width, colors, ms):
    from PIL import Image

    paths = [p for t, p in frames if window[0] <= t <= window[1]]
    images = []
    for p in paths:
        im = Image.open(p).convert("RGB")
        im = im.resize((width, round(im.height * width / im.width)), Image.Resampling.LANCZOS)
        images.append(im.quantize(colors, dither=Image.Dither.FLOYDSTEINBERG))
    images[0].save(OUT / name, save_all=True, append_images=images[1:], duration=ms, loop=0, optimize=True)
    print(f"{name}: {len(images)} frames covering {window[1] - window[0]:.0f} s")


def save_jpg(image, name, quality=88):
    image.convert("RGB").save(OUT / name, quality=quality, optimize=True, progressive=True)


def stills():
    from PIL import Image

    save_jpg(Image.open(airsim_frames()[35][1]), "airsim-city.jpg", 92)
    save_jpg(Image.open(gazebo_frames()[GAZEBO_STILL][1]), "gazebo-people-building.jpg", 92)
    # The source is a whole-desktop screenshot: keep only part of the simulator view.
    save_jpg(Image.open(CHASE).crop((380, 0, 1210, 712)), "icarus7-airsim.jpg", 90)


GAZEBO_STILL = 57


def search_sequence():
    from matplotlib import font_manager
    from PIL import Image, ImageDraw, ImageFont

    regular = font_manager.findfont("DejaVu Sans")
    bold = font_manager.findfont("DejaVu Sans:bold")
    fonts = ImageFont.truetype(bold, 15), ImageFont.truetype(regular, 12)
    looks = [e for e in events(AIRSIM_EVENTS) if e["kind"] == "semantic_visual_inspection"][:7]
    frames = airsim_frames()
    w, h, bar, gap = 400, 225, 46, 8
    sheet = Image.new("RGB", (4 * w + 5 * gap, 2 * (h + bar) + 3 * gap), SURFACE)
    draw = ImageDraw.Draw(sheet)
    for i, e in enumerate(looks):
        p = e["payload"]
        # Nearest review frame to the moment in the middle of this look (drone is stationary).
        middle = (p["image"]["captured_at_unix_ms"] + e["unix_ms"]) / 2000
        path = min(frames, key=lambda f: abs(f[0] + 0.5 - middle))[1]
        x, y = gap + (i % 4) * (w + gap), gap + (i // 4) * (h + bar + gap)
        sheet.paste(Image.open(path).convert("RGB").resize((w, h), Image.Resampling.LANCZOS), (x, y))
        found = bool(p["value"])
        heading = p["view_context"]["aircraft_heading_deg"]
        if found:
            draw.rectangle((x - 3, y - 3, x + w + 2, y + h + bar), outline=ORANGE, width=3)
        draw.text((x + 8, y + h + 5), f"{i + 1}. Heading {heading:.0f}°: house {'seen' if found else 'not seen'}", font=fonts[0], fill=INK)
        detail = "Camera model answered: yes" if found else "Model listed: " + p["answer"]
        draw.text((x + 8, y + h + 26), detail, font=fonts[1], fill=MUTED)
    x, y = gap + 3 * (w + gap) + 18, 2 * gap + h + bar + 40
    for line in ("Turn and look: about 30° per step.", "The camera model is asked", "\"Is there a house visible in this image?\"", "The search stops at the first yes."):
        draw.text((x, y), line, font=fonts[0] if line.startswith(("Turn", "The search")) else fonts[1], fill=INK)
        y += 28
    save_jpg(sheet, "search-sequence.jpg", 85)


def flight_data():
    ev = events(FLIGHT_EVENTS)
    t0 = ev[0]["unix_ms"]
    track = []
    for e in ev:
        if e["kind"] != "state" or "local_position_ned" not in e["payload"]:
            continue
        # A zero-valued field is left out of the recorded message.
        n = e["payload"]["local_position_ned"]
        home = e["payload"]["home_local_position_ned"].get("down_m", 0.0)
        track.append(((e["unix_ms"] - t0) / 1000, n.get("north_m", 0.0), n.get("east_m", 0.0), home - n.get("down_m", 0.0)))
    tools, start, decisions = [], None, []
    for e in ev:
        t, p = (e["unix_ms"] - t0) / 1000, e["payload"]
        if e["kind"] == "agent_decision":
            name = p["response"]["tool_calls"][0]["function"]["name"]
            decisions.append((name, p["latency_ms"] / 1000))
            start = t
        elif e["kind"] == "agent_tool_result":
            tools.append((p["action"], start, t))
    return ev, t0, track, tools, decisions


def style(ax):
    ax.set_facecolor(SURFACE)
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#b5b4ae")
    ax.tick_params(colors=MUTED, labelsize=9)


def plots():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": INK, "axes.labelcolor": MUTED})
    ev, t0, track, tools, decisions = flight_data()
    tool_color = {"takeoff": GREEN, "search_for_object": ORANGE, "orbit": BLUE, "return_home": VIOLET}

    fig, (a, b) = plt.subplots(1, 2, figsize=(12.5, 5.6), width_ratios=(1, 1.25), facecolor=SURFACE)
    fig.suptitle("One recorded Gazebo flight: find a building, circle it once, return and land", x=0.02, ha="left", fontsize=14, fontweight="bold")
    style(a)
    a.plot([r[2] for r in track], [r[1] for r in track], color="#b5b4ae", lw=2)
    for name, start, end in tools:
        part = [r for r in track if start <= r[0] <= end]
        if name in ("orbit", "return_home"):
            a.plot([r[2] for r in part], [r[1] for r in part], color=tool_color[name], lw=2, label=name)
    anchor = next(e["payload"] for e in ev if e["kind"] == "target_anchor")
    hull = anchor["footprint"]["hull"]
    a.fill([p.get("east_m", 0) for p in hull], [p.get("north_m", 0) for p in hull], color=INK, lw=3)
    a.annotate("building face\nmeasured by LiDAR", (0.4, 14), (0.4, 17), ha="center", fontsize=9, color=INK)
    a.plot(0, 0, "o", ms=9, color=INK)
    a.annotate("home", (0, 0), (-4.2, -0.4), fontsize=9)
    a.set_aspect("equal")
    a.set_ylim(bottom=-3)
    a.set_xlabel("east of home (m)")
    a.set_ylabel("north of home (m)")
    a.set_title("Top-down track", loc="left", fontsize=11)
    a.legend(frameon=False, fontsize=9, loc="lower right", bbox_to_anchor=(1.02, 0.0))

    style(b)
    b.plot([r[0] for r in track], [r[3] for r in track], color=INK, lw=2)
    top = max(r[3] for r in track) * 1.22
    for name, start, end in tools:
        b.axvspan(start, end, color=tool_color[name], alpha=0.16, lw=0)
        b.axvline(start, color=tool_color[name], lw=1.2)
        b.text((start + end) / 2, top * 0.98, name, ha="center", va="top", fontsize=9, rotation=90 if name == "takeoff" else 0)
    b.set_ylim(-0.4, top)
    b.set_xlim(0, (ev[-1]["unix_ms"] - t0) / 1000)
    b.set_xlabel("seconds since mission start")
    b.set_ylabel("altitude above home (m)")
    b.set_title("Altitude; shading = tool call in progress", loc="left", fontsize=11)
    fig.text(0.02, 0.012, "Gazebo simulation, 18 Nov 2026. Autopilot position estimate, not simulator ground truth. Models ran on the same laptop behind a chat-completions stand-in server. One flight.", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.04, 1, 0.96))
    fig.savefig(OUT / "flight-path.png", dpi=110, facecolor=SURFACE)
    plt.close(fig)

    total = (ev[-1]["unix_ms"] - t0) / 1000
    warm = sum(e["payload"]["seconds"] for e in ev if e["kind"] == "mission_resource_preparation")
    think = sum(d[1] for d in decisions)
    look = sum(e["payload"]["latency_ms"] for e in ev if e["kind"] == "semantic_visual_inspection") / 1000
    orbit_call = next(s for n, s, _ in tools if n == "orbit")
    anchor_t = next((e["unix_ms"] - t0) / 1000 for e in ev if e["kind"] == "target_anchor")
    look += anchor_t - orbit_call
    parts = [("Detector warm-up, on the ground", warm, "#8b8a84"), ("Mission model choosing the next tool", think, ORANGE), ("Camera model looking and locating", look, VIOLET), ("Flying and everything else", total - warm - think - look, BLUE)]
    fig, (a, b) = plt.subplots(2, 1, figsize=(10, 6.2), height_ratios=(1.55, 1), facecolor=SURFACE)
    fig.suptitle("Where the time went in one recorded flight (n = 1)", x=0.02, ha="left", fontsize=14, fontweight="bold")
    style(a)
    a.grid(axis="y", visible=False)
    names = [f"{i + 1}. {n}" for i, (n, _) in enumerate(decisions)]
    a.barh(names, [d[1] for d in decisions], color=ORANGE, height=0.55)
    a.invert_yaxis()
    a.tick_params(axis="y", length=0, labelcolor=INK)
    a.set_xlim(0, 11.5)
    for i, (_, s) in enumerate(decisions):
        a.text(s + 0.12, i, f"{s:.1f} s", va="center", fontsize=9)
    a.set_xlabel("seconds")
    a.set_title("Mission model time for each decision, by the tool it chose", loc="left", fontsize=11)
    b.set_facecolor(SURFACE)
    left = 0
    for label, s, color in parts:
        b.barh(0, s, left=left, color=color, height=0.5, edgecolor=SURFACE, linewidth=2, label=f"{label}: {s:.1f} s ({100 * s / total:.0f}%)")
        left += s
    b.set_xlim(0, total)
    b.set_ylim(-0.3, 0.3)
    b.axis("off")
    b.set_title(f"Whole mission: {total:.0f} s, mission start to recorded end", loc="left", fontsize=11)
    b.legend(frameon=False, fontsize=9.5, ncols=2, loc="upper left", bbox_to_anchor=(-0.01, 0.02))
    fig.text(0.02, 0.012, "Gazebo simulation, 18 Nov 2026. Both models ran on the same laptop behind a chat-completions stand-in server, not a hosted service. Lower bar sums time by kind; it is not in time order.", fontsize=7, color=MUTED)
    fig.tight_layout(rect=(0, 0.05, 1, 0.96))
    fig.subplots_adjust(bottom=0.19)
    fig.savefig(OUT / "decision-time.png", dpi=110, facecolor=SURFACE)
    plt.close(fig)
    print("time split:", [(n, round(s, 1)) for n, s, _ in parts], "total", round(total, 1))


def main():
    check_inputs()
    OUT.mkdir(parents=True, exist_ok=True)
    orbit_gif("airsim-house-orbit.gif", airsim_frames(), completed_orbit(AIRSIM_EVENTS), 640, 128, 350)
    orbit_gif("gazebo-building-orbit.gif", gazebo_frames(), completed_orbit(GAZEBO_EVENTS), 640, 128, 450)
    stills()
    search_sequence()
    plots()
    for p in sorted(OUT.iterdir()):
        print(f"{p.name:32} {p.stat().st_size / 1024:8.0f} KiB")


if __name__ == "__main__":
    main()
