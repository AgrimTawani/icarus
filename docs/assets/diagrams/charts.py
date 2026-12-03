"""What each diagram shows. Positions are grid columns and rows; see build.py."""

BAD, REPLY, BOTH = {"kind": "bad"}, {"kind": "reply"}, {"both": True}
R = "reply"

CHARTS = {}

CHARTS["system"] = ("flow", {
    "cw": 290, "rh": 120, "w": 220, "h": 72,
    "zones": [("DECIDE", -0.05, 0.75, 3.1, 1.85), ("CHECK AND COMMAND", -0.05, 2.15, 3.1, 3.25),
              ("FLY (SIMULATED)", -0.05, 3.65, 3.1, 4.75)],
    "boxes": {
        "you": ("You\nspeak a mission", "person", 0.55, 0.25),
        "dcm": ("DCM\npicks and checks one step", "code", 0.55, 1.35),
        "ai": ("AI models\nlocal or cloud", "ai", 1.95, 1.35),
        "api": ("Drone API\nsafety checks, path planning", "code", 0.55, 2.75),
        "gw": ("MAVLink gateway\ntranslates for the autopilot", "code", 2.5, 2.75),
        "sensors": ("Sensors\nposition, LiDAR, cameras", "sim", 0.55, 4.25),
        "motors": ("Motors", "sim", 1.53, 4.25, 150, 72),
        "ap": ("ArduPilot\nkeeps the drone stable", "auto", 2.5, 4.25),
    },
    "lines": [
        ("you", "dcm", "", "b", "t"),
        ("dcm", "ai", "state and mission", "r.3", "l.3"),
        ("ai", "dcm", "one action", "l.7", "r.7", REPLY),
        ("dcm", "api", "one request", "b", "t", {"shift": -0.25}),
        ("api", "gw", "approved command", "r", "l"),
        ("gw", "ap", "MAVLink", "b", "t"),
        ("ap", "motors", "", "l", "r"),
        ("motors", "sensors", "", "l", "r"),
        ("sensors", "api", "position, LiDAR", "t", "b", {"kind": "data"}),
        ("sensors", "dcm", "camera", "l", "l", {"kind": "data", "via": [(-0.25, 4.25), (-0.25, 1.35)]}),
    ],
})

CHARTS["words-to-motors"] = ("sequence", {
    "actors": [("you", "You", "person"), ("dcm", "DCM", "code"), ("ai", "AI model", "ai"), ("api", "Drone API", "code"),
               ("gw", "MAVLink gateway", "code"), ("ap", "ArduPilot", "auto")],
    "steps": [
        ("you", "dcm", "“Circle the building”"),
        ("dcm", "ai", "mission, state, tools"),
        ("ai", "dcm", "orbit (building, 5 m)", R),
        ("dcm", "dcm", "check request,\nmeasure building"),
        ("dcm", "api", "orbit request"),
        ("api", "api", "safety checks"),
        ("api", "gw", "flight targets"),
        ("gw", "ap", "MAVLink commands"),
        ("ap", "ap", "drive the motors"),
        ("ap", "api", "position and status", R),
        ("api", "dcm", "result with measured error", R),
        ("dcm", "ai", "what really happened"),
    ],
})

CHARTS["safety-checks"] = ("flow", {
    "cw": 225, "rh": 140, "w": 150, "h": 66,
    "boxes": {
        "req": ("AI request", "ai", 0, 0),
        "valid": ("Valid\ntool call?", "ask", 1, 0, 170, 110),
        "lease": ("Client\nin control?", "ask", 2, 0, 170, 110),
        "limits": ("Within\nlimits?", "ask", 3, 0, 170, 110),
        "path": ("Path clear?\nmost moves", "ask", 4, 0, 170, 110),
        "fly": ("Fly", "auto", 5, 0),
        "no": ("Refused", "stop", 2.5, 1.25, 525, 54),
        "sup": ("Safety supervisor\ncan brake, return or land", "stop", 5, 1.25, 200, 66),
    },
    "lines": [
        ("req", "valid", "", "r", "l"), ("valid", "lease", "yes", "r", "l"), ("lease", "limits", "yes", "r", "l"),
        ("limits", "path", "yes", "r", "l"), ("path", "fly", "yes", "r", "l"),
        ("valid", "no", "no", "b", "l", {"kind": "bad", "via": [(1, 1.25)], "shift": -0.5}),
        ("lease", "no", "no", "b", "t.286", BAD), ("limits", "no", "no", "b", "t.714", BAD),
        ("path", "no", "no", "b", "r", {"kind": "bad", "via": [(4, 1.25)], "shift": -0.5}),
        ("sup", "fly", "watches while armed", "t", "b", BAD),
    ],
})

CHARTS["layers"] = ("flow", {
    "cw": 270, "rh": 118, "w": 210, "h": 68,
    "zones": [("DRONE API (C++)", -0.12, 1.5, 3.12, 4.0)],
    "boxes": {
        "op": ("Operator\nspeaks a mission", "person", 0.5, 0),
        "dcm": ("DCM (Python)\ndecides the next step", "code", 1.5, 0),
        "ai": ("AI models\nlocal or cloud", "ai", 2.6, 0),
        "exec": ("Mission executor\nlease, guardrails, one action", "code", 1.5, 2.05, 230, 68),
        "plan": ("Local planner\nfinds a clear path", "code", 0.45, 2.05),
        "state": ("State engine\nlatest known state", "code", 2.6, 2.05, 200, 68),
        "gw": ("MAVLink gateway", "code", 1.5, 3.4, 230, 68),
        "sup": ("Safety supervisor\nbrake, return or land", "stop", 0.45, 3.4),
        "ap": ("ArduPilot\nflight control", "auto", 1.5, 4.75, 230, 68),
        "mot": ("Simulated motors", "sim", 2.6, 4.75, 200, 68),
    },
    "lines": [
        ("op", "dcm", "", "r", "l"), ("dcm", "ai", "", "r", "l", BOTH),
        ("dcm", "exec", "checked tool call (gRPC)", "b", "t", {"shift": -0.2}),
        ("exec", "plan", "", "l", "r", BOTH), ("state", "exec", "", "l", "r"),
        ("exec", "gw", "approved", "b", "t"), ("sup", "gw", "", "r", "l", BAD),
        ("gw", "state", "telemetry", "r", "b", {"kind": "data", "via": [(2.6, 3.4)]}),
        ("gw", "ap", "MAVLink", "b", "t", BOTH), ("ap", "mot", "", "r", "l"),
    ],
})

CHARTS["one-mission"] = ("sequence", {
    "actors": [("o", "Operator", "person"), ("d", "DCM", "code"), ("l", "Decision model", "ai"), ("v", "Camera model", "ai"),
               ("a", "Drone API", "code"), ("p", "ArduPilot", "auto")],
    "groups": [("REPEAT: TURN AND LOOK", 8, 10, "d", "a")],
    "steps": [
        ("o", "d", "mission"), ("d", "l", "mission, state, tools"), ("l", "d", "take off", R), ("d", "a", "Takeoff"),
        ("a", "p", "checked, then flown"), ("p", "d", "reached altitude (through the Drone API)", R), ("d", "l", "what next?"),
        ("l", "d", "search for a building", R), ("d", "v", "is there a building?"), ("v", "d", "yes or no", R),
        ("d", "a", "Yaw, if no"), ("d", "l", "found at heading 330"), ("l", "d", "orbit the building", R),
        ("note", ("d", "a"), "The building is measured with LiDAR first"), ("d", "a", "Orbit"), ("a", "p", "flown, watched for obstacles"),
        ("l", "d", "return home, then finish", R), ("d", "o", "measured result", R),
    ],
})

CHARTS["processes"] = ("flow", {
    "cw": 290, "rh": 125, "w": 200, "h": 66,
    "zones": [("dcm-fly (PYTHON)", -0.45, -0.5, 0.45, 2.45), ("icarus-drone-api (C++)", 0.75, -0.5, 1.65, 2.45)],
    "boxes": {
        "dcm": ("DCM loop", "code", 0, 0.1), "yolo": ("YOLO detector", "ai", 0, 1), "rec": ("Episode recorder", "code", 0, 1.95),
        "api": ("Drone API\nand MAVLink gateway", "code", 1.2, 0.1, 210, 66),
        "ap": ("ArduPilot SITL", "auto", 2.4, 0.1), "sim": ("Gazebo or AirSim", "sim", 2.4, 2.95),
        "ls": ("llama-server\nlocal mode only", "ai", 0, -1.35), "cl": ("Hosted service\ncloud mode only", "ai", -1.2, 0.1),
    },
    "lines": [
        ("dcm", "api", "gRPC 50051", "r", "l"), ("dcm", "ls", "HTTP, free port", "t", "b"), ("dcm", "cl", "HTTPS", "l", "r"),
        ("api", "ap", "TCP 5760", "r", "l", BOTH), ("ap", "sim", "UDP 9002 / 9003", "b", "t", BOTH),
        ("sim", "api", "LiDAR", "l.25", "b", {"kind": "data", "via": [(1.2, 2.82)]}),
        ("sim", "dcm", "images", "l.75", "l.8", {"kind": "data", "via": [(-0.6, 3.08), (-0.6, 0.26)]}),
    ],
})

CHARTS["decision-loop"] = ("sequence", {
    "actors": [("l", "Mission loop", "code"), ("m", "Decision model", "ai"), ("t", "Tool executor", "code"), ("d", "Drone API", "code")],
    "gap": 250,
    "groups": [("REPEAT UNTIL FINISH OR A STOP CONDITION", 0, 8, "l", "d")],
    "steps": [
        ("l", "d", "read state, health and perception"), ("l", "l", "add vehicle-state line"),
        ("l", "m", "conversation and tool list"), ("m", "l", "one tool call", R), ("l", "l", "check name and values"),
        ("l", "t", "run it"), ("t", "d", "guarded action"), ("d", "t", "final status", R), ("t", "l", "result (the receipt)", R),
    ],
})

CHARTS["same-view-gate"] = ("flow", {
    "cw": 400, "rh": 130, "w": 220, "h": 76,
    "boxes": {
        "open": ("Open\nlooking is allowed", "auto", 0, 0), "yes": ("Seen\ncamera said yes", "ai", 1, 0),
        "no": ("Blocked\nmove before looking again", "stop", 2, 0),
    },
    "lines": [
        ("open", "yes", "camera says found", "r", "l"), ("yes", "no", "cannot be measured", "r", "l", BAD),
        ("yes", "open", "camera says no, or the drone moved", "b", "b", {"via": [(1, 0.8), (0, 0.8)]}),
        ("no", "open", "a move succeeds", "t", "t", {"via": [(2, -0.8), (0, -0.8)]}),
    ],
})

CHARTS["drone-api-inside"] = ("flow", {
    "cw": 270, "rh": 125, "w": 200, "h": 66,
    "zones": [("icarus-drone-api", -0.55, 0.45, 3.55, 4.55)],
    "boxes": {
        "client": ("Python client (DCM)", "code", 1.5, 0), "srv": ("Service layer", "code", 1.5, 1),
        "auth": ("Authority manager\nwho is in control", "code", 0, 1), "store": ("Action store\nstatus of each action", "code", 3, 1),
        "exec": ("Mission executor", "code", 1.5, 2.1), "guard": ("Guardrails\nis it allowed?", "stop", 0, 2.1),
        "plan": ("Local planner\nis there a path?", "code", 3, 2.1),
        "per": ("Perception engine\nLiDAR", "code", 0, 3.1), "sup": ("Safety supervisor", "stop", 0, 4.1),
        "gw": ("MAVLink gateway", "code", 1.5, 4.1), "state": ("State engine", "code", 3, 3.1), "ap": ("ArduPilot", "auto", 1.5, 5.1),
    },
    "lines": [
        ("client", "srv", "gRPC", "b", "t"), ("srv", "auth", "", "l", "r"), ("srv", "exec", "", "b", "t"),
        ("exec", "store", "", "r.25", "l", {"via": [(2.3, 1.97), (2.3, 1)]}), ("exec", "guard", "", "l", "r"),
        ("exec", "plan", "", "r.75", "l.75"), ("exec", "gw", "", "b", "t"), ("sup", "gw", "", "r", "l", BAD),
        ("per", "exec", "", "r", "b.2", {"kind": "data", "via": [(1.278, 3.1)]}), ("per", "sup", "", "b", "t", {"kind": "data"}),
        ("gw", "state", "telemetry", "r", "b", {"kind": "data", "via": [(3, 4.1)]}),
        ("state", "exec", "", "l", "b.8", {"kind": "data", "via": [(1.722, 3.1)]}), ("gw", "ap", "TCP", "b", "t", BOTH),
    ],
    "notes": [("The state engine also feeds the safety supervisor.", 2.45, 4.35, 360, 24)],
})

CHARTS["control-lease"] = ("sequence", {
    "actors": [("c", "Python client", "code"), ("s", "Drone API", "code"), ("a", "Authority manager", "code"), ("e", "Executor", "code")],
    "gap": 260, "groups": [("EVERY 3 SECONDS", 5, 6, "c", "s")],
    "steps": [
        ("c", "s", "Connect (client id)"), ("s", "c", "session id", R), ("c", "s", "AcquireControl (role)"),
        ("s", "a", "check priority"), ("a", "c", "lease id and expiry time", R), ("c", "s", "RenewControl"), ("s", "c", "new expiry time", R),
        ("c", "s", "Takeoff (session, lease)"), ("s", "e", "submit"), ("e", "a", "is this lease valid?"), ("e", "c", "accepted or rejected", R),
        ("c", "s", "WatchActionStatus"), ("s", "c", "executing, then final state", R), ("c", "s", "ReleaseControl, CloseSession"),
    ],
})

CHARTS["action-states"] = ("flow", {
    "cw": 250, "rh": 92, "w": 205, "h": 62,
    "boxes": {
        "new": ("New request", "person", 0, 2), "acc": ("ACCEPTED", "code", 1.25, 2), "exe": ("EXECUTING", "code", 2.5, 2),
        "rej": ("REJECTED\nguardrails say no", "stop", 0, 4), "can": ("CANCELLED", "stop", 1.25, 4),
        "ok": ("SUCCEEDED\nmeasured completion", "auto", 4, 0), "fail": ("FAILED\ncommand failed", "stop", 4, 1),
        "time": ("TIMED_OUT\ntoo slow", "stop", 4, 2), "pre": ("PREEMPTED\ncontrol lost", "stop", 4, 3),
        "saf": ("ABORTED_BY_SAFETY\nsafety rule", "stop", 4, 4),
    },
    "lines": [
        ("new", "acc", "allowed", "r", "l"), ("acc", "exe", "starts", "r", "l"), ("new", "rej", "refused", "b", "t"),
        ("acc", "can", "cancelled", "b", "t"), ("exe", "can", "cancelled", "b", "r", {"via": [(2.5, 4)], "shift": 0.3}),
        ("exe", "ok", "", "r", "l", {"via": [(3.25, 2), (3.25, 0)]}), ("exe", "fail", "", "r", "l", {"via": [(3.25, 2), (3.25, 1)]}),
        ("exe", "time", "", "r", "l"), ("exe", "pre", "", "r", "l", {"via": [(3.25, 2), (3.25, 3)]}),
        ("exe", "saf", "", "r", "l", {"via": [(3.25, 2), (3.25, 4)]}),
    ],
})

CHARTS["episode-recording"] = ("flow", {
    "cw": 270, "rh": 95, "w": 205, "h": 66,
    "boxes": {
        "s": ("Drone state\nand perception", "sim", 0, 0), "d": ("Model decisions", "ai", 0, 1), "a": ("Commands, replies\nand safety checks", "code", 0, 2),
        "r": ("Episode recorder", "code", 1.1, 1), "e": ("events.jsonl", "person", 2.1, 1, 160, 66), "seal": ("Seal\nhashes, read-only", "auto", 3.1, 1, 180, 66),
        "rep": ("Strict replay", "code", 4.2, 0), "lat": ("Latency report", "code", 4.2, 1), "dec": ("Decision replay", "code", 4.2, 2),
    },
    "lines": [
        ("s", "r", "", "r", "t", {"via": [(1.1, 0)]}), ("d", "r", "", "r", "l"), ("a", "r", "", "r", "b", {"via": [(1.1, 2)]}),
        ("r", "e", "", "r", "l"), ("e", "seal", "", "r", "l"),
        ("seal", "rep", "", "r", "l", {"via": [(3.65, 1), (3.65, 0)]}), ("seal", "lat", "", "r", "l"),
        ("seal", "dec", "", "r", "l", {"via": [(3.65, 1), (3.65, 2)]}),
    ],
})

CHARTS["finish-check"] = ("flow", {
    "cw": 300, "rh": 160, "w": 210, "h": 70,
    "boxes": {
        "c": ("Model says it finished", "ai", 0, 0), "q": ("Did every\nlatest call\nsucceed?", "ask", 1, 0, 220, 120),
        "ok": ("Completed", "auto", 2.1, 0), "b": ("Sent back once\nwith the failed steps", "stop", 1, 1.1),
        "n": ("Model answers\nagain", "ask", 2.1, 1.1, 200, 110), "i": ("Incomplete", "person", 3.2, 1.1),
        "f": ("Delivered, but marked\nunresolved_failures", "stop", 2.1, 2.1, 230, 70),
    },
    "lines": [
        ("c", "q", "", "r", "l"), ("q", "ok", "yes", "r", "l"), ("q", "b", "no", "b", "t", BAD), ("b", "n", "", "r", "l"),
        ("n", "i", "incomplete", "r", "l"), ("n", "f", "completed again", "b", "t", BAD),
    ],
})

CHARTS["control-chain"] = ("flow", {
    "cw": 265, "rh": 125, "w": 205, "h": 70,
    "zones": [("ICARUS", -0.5, 0.45, 2.5, 1.5), ("ARDUPILOT", -0.5, 1.8, 3.5, 4.25), ("SIMULATION", -0.5, 4.55, 3.5, 5.6)],
    "boxes": {
        "act": ("Accepted action", "person", 0, 0), "ex": ("Mission executor", "code", 0, 1), "gw": ("MAVLink gateway", "code", 2, 1),
        "pos": ("Position loop\nwhere?", "auto", 2, 2.45), "vel": ("Velocity loop\nhow fast?", "auto", 3, 2.45),
        "att": ("Attitude loop\nwhat tilt?", "auto", 3, 3.6), "rate": ("Rate loop\nhow fast to rotate?", "auto", 2, 3.6), "mix": ("Motor mixer", "auto", 1, 3.6),
        "ekf": ("EKF\nestimates position", "auto", 0, 2.45), "mot": ("Motors", "sim", 1, 5.15), "body": ("Aircraft and sensors", "sim", 0, 5.15),
    },
    "lines": [
        ("act", "ex", "", "b", "t"), ("ex", "gw", "flight target", "r", "l"), ("gw", "pos", "mode and target", "b", "t"), ("pos", "vel", "", "r", "l"),
        ("vel", "att", "", "b", "t"), ("att", "rate", "", "l", "r"), ("rate", "mix", "", "l", "r"), ("mix", "mot", "", "b", "t"),
        ("mot", "body", "", "l", "r"), ("body", "ekf", "sensors", "t", "b", {"kind": "data", "shift": -0.1}), ("ekf", "pos", "estimate", "r", "l", {"kind": "data"}),
        ("ekf", "gw", "telemetry", "t", "b.25", {"kind": "data", "via": [(0, 1.68), (1.805, 1.68)], "shift": -0.1}),
    ],
})

CHARTS["goto-steps"] = ("sequence", {
    "actors": [("e", "Executor", "code"), ("g", "MAVLink gateway", "code"), ("a", "ArduPilot", "auto")], "gap": 340,
    "steps": [
        ("e", "g", "ask for GUIDED mode"), ("g", "a", "SET_MODE, wait for heartbeat"), ("e", "g", "current position as first target"),
        ("g", "a", "position target (no movement)"), ("e", "g", "speed"), ("g", "a", "DO_CHANGE_SPEED, wait for ACK"),
        ("e", "e", "plan around obstacles"), ("e", "g", "each path corner"), ("g", "a", "position target"),
        ("e", "e", "about every 50 ms: check\nstate, lease, clearance"),
    ],
})

CHARTS["gazebo-motors"] = ("flow", {
    "cw": 285, "rh": 140, "w": 170, "h": 70,
    "zones": [("GAZEBO", 0.82, -0.6, 4.5, 1.0)],
    "boxes": {
        "ap": ("ArduPilot SITL", "auto", 0, 0), "pl": ("ArduPilot plugin", "code", 1.2, 0), "br": ("MotorBridge", "code", 2.2, 0),
        "mo": ("Motor model", "sim", 3.1, 0), "bo": ("Aircraft", "sim", 4.1, 0),
    },
    "lines": [
        ("ap", "pl", "motor outputs", "r.3", "l.3"), ("pl", "ap", "sensor state", "l.7", "r.7", {"kind": "data"}),
        ("pl", "br", "0 to 1", "r", "l"), ("br", "mo", "speed", "r", "l"), ("mo", "bo", "thrust", "r", "l"),
        ("bo", "pl", "IMU and pose", "b", "b", {"kind": "data", "via": [(4.1, 0.7), (1.2, 0.7)]}),
    ],
})

CHARTS["one-gateway"] = ("flow", {
    "cw": 270, "rh": 110, "w": 205, "h": 66,
    "boxes": {
        "ex": ("Mission executor", "code", 0, 0), "su": ("Safety supervisor", "stop", 0, 1), "gw": ("MAVLink gateway\nonly command path", "code", 1.15, 0.5, 210, 80),
        "ap": ("ArduPilot SITL", "auto", 2.4, 0.5), "st": ("State engine", "code", 0.7, 2), "ev": ("Event stream", "code", 1.6, 2),
        "br": ("Gazebo sensor bridge\nsensor data only", "sim", 2.4, 2),
    },
    "lines": [
        ("ex", "gw", "", "r", "l.25"), ("su", "gw", "", "r", "l.75", BAD), ("gw", "ap", "TCP 5760", "r", "l", BOTH),
        ("gw", "st", "", "b.3", "t", {"kind": "data"}), ("gw", "ev", "", "b.7", "t", {"kind": "data"}), ("br", "ap", "UDP 14562", "t", "b", {"kind": "data"}),
    ],
})

CHARTS["mavlink-replies"] = ("sequence", {
    "actors": [("e", "Executor", "code"), ("g", "MAVLink gateway", "code"), ("a", "ArduPilot", "auto")], "gap": 340,
    "steps": [
        ("e", "g", "SetMode (GUIDED)"), ("g", "a", "SET_MODE"), ("a", "g", "HEARTBEAT shows GUIDED", R), ("g", "e", "confirmed", R),
        ("e", "g", "SetGroundSpeed (3 m/s)"), ("g", "a", "DO_CHANGE_SPEED"), ("a", "g", "COMMAND_ACK", R), ("g", "e", "accepted", R),
        ("e", "g", "GotoLocal (target)"), ("g", "a", "SET_POSITION_TARGET_LOCAL_NED"),
        ("note", ("g", "a"), "No reply: the executor watches the position"),
    ],
})

CHARTS["model-roles"] = ("flow", {
    "cw": 290, "rh": 125, "w": 215, "h": 70,
    "boxes": {
        "m": ("Mission loop", "code", 0, 0), "r": ("Decision model\nlocal or cloud", "ai", 1.15, 0), "c": ("Camera tools", "code", 0, 1.15),
        "v": ("Camera model\nlocal or cloud", "ai", 1.15, 1.15), "y": ("YOLO detector\nalways local", "ai", 1.15, 2.15), "d": ("Drone API\nsafety checks", "code", -1.15, 0),
    },
    "lines": [
        ("m", "r", "tools, state", "r.25", "l.25"), ("r", "m", "one action", "l.75", "r.75", REPLY), ("m", "d", "checked", "l", "r"),
        ("m", "c", "camera tool", "b.3", "t.3"), ("c", "m", "evidence", "t.75", "b.75", {"kind": "data"}),
        ("c", "v", "image, question", "r.25", "l.25"), ("v", "c", "answer", "l.75", "r.75", REPLY),
        ("c", "y", "image, then counts back", "b", "l", {"both": True, "via": [(0, 2.15)]}),
    ],
})

CHARTS["local-or-cloud"] = ("flow", {
    "cw": 285, "rh": 135, "w": 200, "h": 68,
    "boxes": {
        "a": ("dcm-fly", "person", 0, 1), "b": ("Which\n--runtime?", "ask", 1, 1, 190, 108), "c": ("Settings\nvalid?", "ask", 2, 0, 180, 104),
        "d": ("Service reachable,\nkey OK?", "ask", 3, 0, 240, 116), "x": ("Stop\nsuggest --runtime local", "stop", 2.5, -1.1),
        "e": ("Connect to drone", "code", 3, 1), "f": ("Prepare\ntake control, load YOLO and model", "code", 3, 2, 260, 68), "g": ("Ready for missions", "auto", 2, 2),
    },
    "lines": [
        ("a", "b", "", "r", "l"), ("b", "c", "cloud", "t", "l", {"via": [(1, 0)]}), ("b", "e", "local", "r", "l"), ("c", "d", "yes", "r", "l"), ("d", "e", "yes", "b", "t"),
        ("c", "x", "no", "t", "l", {"kind": "bad", "via": [(2, -1.1)]}), ("d", "x", "no", "t", "r", {"kind": "bad", "via": [(3, -1.1)]}),
        ("e", "f", "", "b", "t"), ("f", "g", "", "l", "r"),
    ],
})

CHARTS["cloud-decision"] = ("sequence", {
    "actors": [("l", "Mission loop", "code"), ("w", "Worker thread", "code"), ("s", "Hosted service", "ai")], "gap": 340,
    "steps": [
        ("l", "w", "start, with a 60 s deadline"), ("w", "s", "POST /chat/completions"), ("s", "w", "429 or 5xx", R), ("w", "w", "wait Retry-After,\nelse 1, 2, 4 s"),
        ("w", "s", "POST again (up to 3 retries)"), ("s", "w", "reply with a tool call", R), ("w", "l", "message", R),
        ("note", ("l", "s"), "On deadline or operator stop, the loop leaves at once and drops a late reply"),
    ],
})

CHARTS["cloud-camera-answer"] = ("flow", {
    "cw": 285, "rh": 140, "w": 205, "h": 70,
    "boxes": {
        "a": ("Ask\nin a strict answer format", "code", 0, 0), "b": ("HTTP 400?", "ask", 1, 0, 180, 104), "c": ("Use the answer", "auto", 2, 0),
        "d": ("Ask again\nformat written in prompt", "code", 1, 1.1), "e": ("Worked?", "ask", 2, 1.1, 170, 100),
        "f": ("Use it and remember\nfor this session", "auto", 3, 1.1), "g": ("Question fails\nnothing remembered", "stop", 2, 2.1),
    },
    "lines": [
        ("a", "b", "", "r", "l"), ("b", "c", "no", "r", "l"), ("b", "d", "yes", "b", "t", BAD), ("d", "e", "", "r", "l"), ("e", "f", "yes", "r", "l"), ("e", "g", "no", "b", "t", BAD),
    ],
})

CHARTS["three-ways-of-seeing"] = ("flow", {
    "cw": 280, "rh": 125, "w": 205, "h": 70,
    "boxes": {
        "cam": ("Camera picture", "sim", 0, 0.5), "lid": ("LiDAR scan", "sim", 0, 2.5), "y": ("YOLO\nalways local", "ai", 1.1, 0), "v": ("Camera model (VLM)\nlocal or cloud", "ai", 1.1, 1),
        "map": ("Obstacle map", "code", 1.1, 2.5), "mod": ("Decision model\nchooses the next tool", "ai", 2.3, 0.5), "loc": ("Target measurement", "code", 2.3, 1.7),
        "fly": ("Fly to the target\napproach, orbit, overfly", "auto", 3.4, 1.7), "safe": ("Planner, safety stops", "stop", 2.3, 2.75),
    },
    "lines": [
        ("cam", "y", "", "r", "l", {"via": [(0.55, 0.5), (0.55, 0)]}), ("cam", "v", "", "r", "l", {"via": [(0.55, 0.5), (0.55, 1)]}),
        ("y", "mod", "counts", "r", "l.25", {"via": [(1.7, 0), (1.7, 0.36)]}), ("v", "mod", "answers", "r.3", "l.75", {"via": [(1.7, 0.888), (1.7, 0.64)]}),
        ("v", "loc", "where in picture", "b", "l.25", {"via": [(1.1, 1.56)]}), ("lid", "map", "", "r", "l"),
        ("map", "loc", "distance, shape", "t", "l.75", {"kind": "data", "via": [(1.1, 1.84)]}), ("map", "safe", "", "r", "l", {"kind": "data", "via": [(1.7, 2.5), (1.7, 2.75)]}),
        ("loc", "fly", "measured", "r", "l"),
    ],
})

CHARTS["picture-to-target"] = ("flow", {
    "cw": 290, "rh": 140, "w": 210, "h": 72,
    "boxes": {
        "a": ("1  Record\npose, picture, depth, LiDAR", "sim", 0, 0), "b": ("2  Ask camera model\nis it here, and where?", "ai", 1, 0), "c": ("3  Project LiDAR\ninto the picture", "code", 2, 0),
        "d": ("4  Does a\ncluster match?", "ask", 3, 0, 200, 112), "e": ("5  Measure\ndistance, outline, height", "code", 3, 1.15), "f": ("6  Register target\nwith an ID", "code", 2, 1.15),
        "g": ("7  Fly using the ID", "auto", 1, 1.15), "x": ("Not found\nno target flight", "stop", 0, 1.15), "r": ("Turn or step closer\nup to 5 tries", "stop", 1.5, -1.0),
    },
    "lines": [
        ("a", "b", "", "r", "l"), ("b", "c", "seen", "r", "l"), ("c", "d", "", "r", "l"), ("d", "e", "yes", "b", "t"), ("e", "f", "", "l", "r"), ("f", "g", "", "l", "r"),
        ("b", "x", "not seen", "b", "r", {"kind": "bad", "via": [(1, 0.55), (0.5, 0.55), (0.5, 1.15)]}),
        ("d", "r", "no", "t", "r", {"kind": "bad", "via": [(3, -1.0)]}), ("r", "a", "try again", "l", "t", {"kind": "bad", "via": [(0, -1.0)]}),
    ],
})

CHARTS["clearance"] = ("flow", {
    "cw": 290, "rh": 110, "w": 210, "h": 70,
    "boxes": {
        "s": ("LiDAR scan", "sim", 0, 1), "m": ("Obstacle map\nexpires after 750 ms", "code", 1, 1), "p": ("Planner\nkeeps 2.5 m", "code", 2.2, 0),
        "l": ("Live check\nnever under 2.0 m", "code", 2.2, 1), "q": ("Safety supervisor\nstops at 2.5 m ahead", "stop", 2.2, 2), "b": ("BRAKE", "stop", 3.6, 1, 150, 70),
    },
    "lines": [
        ("s", "m", "", "r", "l"), ("m", "p", "", "r", "l", {"via": [(1.6, 1), (1.6, 0)]}), ("m", "l", "", "r", "l"), ("m", "q", "", "r", "l", {"via": [(1.6, 1), (1.6, 2)]}),
        ("p", "b", "no path", "r", "t", {"kind": "bad", "via": [(3.6, 0)], "shift": -0.3}), ("l", "b", "too close", "r", "l", BAD), ("q", "b", "", "r", "b", {"kind": "bad", "via": [(3.6, 2)]}),
        ("m", "b", "data too old", "b", "b.8", {"kind": "bad", "via": [(1, 2.75), (3.755, 2.75)]}),
    ],
})

CHARTS["supervisor"] = ("flow", {
    "cw": 360, "rh": 126, "w": 220, "h": 66,
    "boxes": {
        "s": ("Every 100 ms, while armed", "person", 0, 0, 230, 54),
        "a": ("Link and state good?", "ask", 0, 1, 240, 96), "l": ("Lease valid?", "ask", 0, 2, 240, 96),
        "p": ("LiDAR fresh,\npath ahead safe?", "ask", 0, 3, 240, 96), "k": ("Battery known?", "ask", 0, 4, 240, 96),
        "e": ("Battery above 20%?", "ask", 0, 5, 240, 96), "w": ("Battery above 30%?", "ask", 0, 6, 240, 96),
        "h": ("Home known?", "ask", 0, 7, 240, 96), "f": ("Inside the fence?", "ask", 0, 8, 240, 96), "ok": ("No action", "auto", 0, 9, 220, 60),
        "b1": ("BRAKE, then RTL after 5 s", "stop", 1, 1.5, 240, 66), "b2": ("BRAKE", "stop", 1, 3.5, 240, 66),
        "ld": ("LAND", "stop", 1, 5, 240, 66), "r1": ("RTL\nreturn to launch", "stop", 1, 6, 240, 66), "b3": ("BRAKE", "stop", 1, 7, 240, 66),
        "r2": ("RTL\nreturn to launch", "stop", 1, 8, 240, 66),
    },
    "lines": [
        ("s", "a", "", "b", "t"), ("a", "l", "yes", "b", "t"), ("l", "p", "yes", "b", "t"), ("p", "k", "yes", "b", "t"), ("k", "e", "yes", "b", "t"),
        ("e", "w", "yes", "b", "t"), ("w", "h", "yes", "b", "t"), ("h", "f", "yes", "b", "t"), ("f", "ok", "yes", "b", "t"),
        ("a", "b1", "no", "r", "t", {"kind": "bad", "via": [(1, 1)], "shift": -0.4}), ("l", "b1", "no", "r", "b", {"kind": "bad", "via": [(1, 2)], "shift": -0.4}),
        ("p", "b2", "no", "r", "t", {"kind": "bad", "via": [(1, 3)], "shift": -0.4}), ("k", "b2", "no", "r", "b", {"kind": "bad", "via": [(1, 4)], "shift": -0.4}),
        ("e", "ld", "no", "r", "l", BAD), ("w", "r1", "no", "r", "l", BAD), ("h", "b3", "no", "r", "l", BAD), ("f", "r2", "no", "r", "l", BAD),
    ],
})

CHARTS["program-crash"] = ("sequence", {
    "actors": [("d", "DCM", "code"), ("s", "Safety supervisor", "stop"), ("a", "ArduPilot", "auto")], "gap": 300,
    "steps": [
        ("d", "d", "program crashes"), ("note", ("s", "s"), "Lease runs out"), ("s", "a", "BRAKE (at most 30 s later)"),
        ("note", ("s", "s"), "5 s pass"), ("s", "a", "RTL"), ("a", "a", "flies home and lands"),
    ],
})

CHARTS["gazebo-connections"] = ("flow", {
    "cw": 290, "rh": 135, "w": 200, "h": 68,
    "boxes": {
        "d": ("DCM (Python)", "code", 0, 0), "a": ("Drone API", "code", 1.15, 0), "s": ("ArduPilot SITL", "auto", 2.35, 0), "g": ("Gazebo", "sim", 1.15, 1.6, 230, 68),
        "b": ("Sensor bridge", "code", 2.35, 1.6), "v": ("Video viewer", "person", 1.15, 2.6),
    },
    "lines": [
        ("d", "a", "gRPC 50051", "r", "l"), ("a", "s", "TCP 5760", "r", "l", BOTH), ("g", "a", "LiDAR topic", "t.25", "b.212", {"kind": "data", "shift": -0.1}),
        ("g", "d", "camera and depth", "l", "b", {"kind": "data", "via": [(0, 1.6)]}), ("g", "b", "sensors", "r", "l", {"kind": "data"}),
        ("b", "s", "UDP 14562", "t", "b", {"kind": "data"}), ("s", "g", "UDP 9002", "b.15", "t.85", {"both": True, "via": [(2.108, 0.8), (1.428, 0.8)]}),
        ("g", "v", "UDP 5600, 5601", "b", "t", {"kind": "data"}),
    ],
})

CHARTS["airsim-connections"] = ("flow", {
    "cw": 290, "rh": 135, "w": 200, "h": 68,
    "boxes": {
        "d": ("DCM (Python)", "code", 0, 0), "a": ("Drone API", "code", 1.15, 0), "s": ("ArduPilot SITL", "auto", 2.35, 0),
        "b": ("Sensor bridge\nread only", "code", 1.15, 1.2), "g": ("AirSim\nUnreal world", "sim", 2.35, 1.2, 200, 68),
    },
    "lines": [
        ("d", "a", "gRPC 50051", "r", "l"), ("a", "s", "TCP 5760", "r", "l", BOTH), ("s", "g", "UDP 9002, 9003", "b", "t", BOTH),
        ("g", "b", "RPC 41451", "l", "r", {"kind": "data"}), ("b", "a", "UDP 41452 LiDAR", "t", "b", {"kind": "data"}),
        ("g", "d", "RPC 41451: pictures and depth", "b", "b", {"kind": "data", "via": [(2.35, 1.95), (0, 1.95)]}),
    ],
})

CHARTS["harness"] = ("flow", {
    "cw": 250, "rh": 125, "w": 205, "h": 72,
    "zones": [("ICARUS: THE HARNESS", 0.72, -0.75, 4.5, 2.8)],
    "boxes": {
        "you": ("You\nspeak a mission", "person", 0, 0.75, 180, 72),
        "loop": ("Agent loop\npick, run, see what happened", "code", 1.3, 0.75, 225, 90),
        "see": ("See\nsearch, describe, count", "ai", 2.65, 0), "mea": ("Measure\nLiDAR and depth", "ai", 2.65, 0.75),
        "act": ("Act\napproach, orbit, survey", "ai", 2.65, 1.5),
        "ctl": ("Drone control\nplan, check, fly", "code", 3.9, 1.5, 190, 72), "rec": ("Record\nreplay and score", "sim", 1.3, 2.3, 225, 66),
        "model": ("AI model\nswap local or cloud", "person", 1.3, -1.3, 225, 72), "drone": ("Drone\nArduPilot", "auto", 5.1, 1.5, 150, 72),
    },
    "lines": [
        ("you", "loop", "", "r", "l"), ("model", "loop", "", "b", "t", {"both": True}),
        ("loop", "see", "", "r.25", "l", {"via": [(2.05, 0.57), (2.05, 0)]}), ("loop", "mea", "tools", "r", "l"),
        ("loop", "act", "", "r.75", "l", {"via": [(2.05, 0.93), (2.05, 1.5)]}),
        ("act", "ctl", "", "r", "l"), ("ctl", "drone", "MAVLink", "r", "l"), ("loop", "rec", "", "b", "t"),
        ("drone", "see", "what the drone senses", "t", "t", {"kind": "data", "via": [(5.1, -1.1), (2.65, -1.1)], "shift": 0.1}),
    ],
})
