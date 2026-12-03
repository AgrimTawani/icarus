# Related work

How other projects let language models fly drones and robots, and what Icarus shares with them.

Paper figures were read from online versions by an automated reader. Check a figure against its paper before you quote it. Papers marked * were read only as an abstract, model card or summary.

## The short version

1. No surveyed project reports good results from a small model (3–4 billion parameters) as a multi-step drone agent, unless it was trained on its own tools.
2. Strong designs agree with Icarus: give the model **big skills**, run loops **in code**, and **check** its work.
3. What Icarus still lacks is a model trained on its own flights.

## Drone agents

| Project | The model writes | Reported result |
| --- | --- | --- |
| [TypeFly](https://arxiv.org/abs/2312.14950) ([site](https://typefly.github.io)) | A whole program in a tiny language, run while it is being written | 34 % fewer output tokens; 62 % faster first response with streaming; 10 of 10 on 10 of 11 tasks, large cloud model |
| [PromptCraft](https://arxiv.org/abs/2306.17582) | Python, reviewed by a human | Demonstrations |
| [GSCE](https://arxiv.org/abs/2502.12531)* | Python from guidelines and examples | Over 90 % on 44 tasks, from a second source |
| [AeroAgent](https://arxiv.org/abs/2311.15033) | One operation at a time, with picture memory | Compared with a trained baseline by reward; prompting was slow |
| [REAL](https://arxiv.org/abs/2311.01403) | Controller choices, 0.1–1 Hz | Altitude error about 30 to 10 cm |
| [SPINE](https://arxiv.org/abs/2410.03035) | A short plan; only the first step runs | 94.3 % simulated, 100 % real; about half the time of planning once |
| [SPINE, distilled](https://arxiv.org/abs/2505.09477) | The same, small onboard model | 3B model: 9.2 % stock, 72.7 % trained, 100 % for the large teacher |
| [Taking Flight with Dialogue](https://arxiv.org/abs/2506.07509) | One turn or move | 3–4B models: 30–40 % |
| [PEACE](https://arxiv.org/abs/2606.00104) | One typed plan, limited retries | Demonstrations, 108 prompts |
| [SRDrone](https://arxiv.org/abs/2508.15501) | A behaviour tree, then repairs | 96.25 % real-world |
| [MAVLink/MCP harness](https://arxiv.org/abs/2601.15486) | Tool calls, 98 tools | Large models 76–100 %; models up to 8B pass 2 simple missions and fail 6 multi-step ones |
| [DroneCATS](https://arxiv.org/abs/2609.01404) | One small action per picture | Qwen3.5: 27B 39.4 %, 9B 21.2 %, **4B 6.2 %**; trained 2B 31.2 % |
| [AERIS](https://arxiv.org/abs/2606.30151) | A fixed-form decision every 2 s | 20.5–25.8 % on AerialVLN |
| [CognitiveDrone](https://arxiv.org/abs/2503.01378)* | Velocity, 10 Hz | 59.6 %, 77.2 % with a reasoner |
| [UAV-VLA](https://arxiv.org/abs/2501.05014)*, [UAV-CodeAgents](https://arxiv.org/abs/2505.07236) | Waypoints before flight | Pre-flight planning only |
| [NeLV](https://arxiv.org/abs/2510.21739) | Reads the request; other planners fly | Demonstrations |
| [Swarm-GPT](https://arxiv.org/abs/2312.01059), [SwarmGPT](https://arxiv.org/abs/2412.08428) | Choreography | Not mission agents |
| [NavGPT](https://arxiv.org/abs/2305.16986)* | One step from view descriptions | Below trained models |

## Robot agents

| Project | The model writes | Reported result |
| --- | --- | --- |
| [Code as Policies](https://arxiv.org/abs/2209.07753) | Python, with helper functions it invents | 39.8 % HumanEval |
| [ROSA](https://arxiv.org/abs/2410.06472) | Tool calls to a robot system | A few seconds per query; no accuracy numbers |
| [ROS-LLM](https://arxiv.org/abs/2406.19741) | Action list, code or behaviour tree | Tests use action lists |
| [BTGenBot](https://arxiv.org/abs/2403.12761), [BTGenBot-2](https://arxiv.org/abs/2602.01870) | A behaviour tree | Trained 1B: 84.6 %, 90.4 % with checkers; 5.1–11 s per tree |
| [LLM-BT](https://arxiv.org/abs/2404.05134)* | Steps made into a tree | Simulation only |

Another study ([2603.03148](https://arxiv.org/abs/2603.03148)) reports embodied agents that take 30–150 s per reply and "hallucinate success".

## Small models that call tools

| Project | Idea | Reported result |
| --- | --- | --- |
| [Octopus v2](https://arxiv.org/abs/2404.01744) | One special token per tool | 99.5 % on 20 phone tools; needs training |
| [TinyAgent](https://arxiv.org/abs/2409.00608) ([model](https://huggingface.co/squeeze-ai-lab/TinyAgent-1.1B)) | Trained to plan; a picker shows fewer tools | 78.9 to 80.1 % for 1.1B |
| [Gorilla OpenFunctions v2](https://huggingface.co/gorilla-llm/gorilla-openfunctions-v2)* | Short call text | 83.67 % on a tool benchmark |
| [Agentic Plan Caching](https://arxiv.org/abs/2506.14852) | Reuse plans from finished runs | −50 % cost, 96.6 % of accuracy |
| [xLAM-2-3b](https://huggingface.co/Salesforce/xLAM-2-3b-fc-r), [Hammer 2.1](https://huggingface.co/MadeAgents/Hammer2.1-3b) ([paper](https://arxiv.org/abs/2410.04587)) | Trained tool callers | Non-commercial or research licences |
| [RAG-MCP](https://arxiv.org/abs/2505.03275) | Show only relevant tools | 13.6 to 43.1 % tool choice accuracy |
| [2607.15593](https://arxiv.org/pdf/2607.15593) | Many tools, large test | 92.4 % with 15 tools, 78.2 % with 640 |

Also useful: [TRAJECT-Bench](https://arxiv.org/pdf/2510.04550), [ToolRet](https://arxiv.org/abs/2503.01763), [Berkeley function-calling board](https://gorilla.cs.berkeley.edu/leaderboard.html).

## Frameworks

| Framework | What it is | Use in Icarus |
| --- | --- | --- |
| [DSPy](https://dspy.ai/current/diving-deeper/react/) ([code](https://github.com/stanfordnlp/dspy/blob/main/dspy/predict/react.py), [optimizers](https://raw.githubusercontent.com/stanfordnlp/dspy/main/docs/docs/learn/optimization/optimizers.md), [GEPA](https://arxiv.org/abs/2507.19457), [guide](https://langwatch.ai/docs/improve-your-agent/optimize-with-dspy)) | Builds and tunes model programs | Not in flight: it adds no speed and has no deadline or stop handling. Tuning prompts offline is possible |
| [ZeroClaw](https://github.com/zeroclaw-labs/zeroclaw) | A personal-assistant agent in Rust | Not used: no prompt-cache or local-model handling |
| [ReWOO](https://arxiv.org/abs/2305.18323) | Plan first, then run | Saves model calls that Icarus already finds cheap |
| [LLMCompiler](https://arxiv.org/abs/2312.04511) | Runs planned calls in parallel | One drone does one thing at a time |

## Model server

Icarus's local model runs on llama.cpp. These sources shape the design:

| Source | What it says |
| --- | --- |
| [Tool calling](https://github.com/ggml-org/llama.cpp/blob/master/docs/function-calling.md), [PR 9639](https://github.com/ggml-org/llama.cpp/pull/9639), [PR 12034](https://github.com/ggml-org/llama.cpp/pull/12034), [PR 12379](https://github.com/ggml-org/llama.cpp/pull/12379) | Native tool calls, with grammar built from the tool schemas |
| [PR 15293](https://github.com/ggml-org/llama.cpp/pull/15293), [PR 16382](https://github.com/ggml-org/llama.cpp/pull/16382), [issue 24714](https://github.com/ggml-org/llama.cpp/issues/24714) | Hybrid models such as [Qwen3.5-4B](https://huggingface.co/Qwen/Qwen3.5-4B) reuse the cache only when the prompt grows at the end |
| [PR 22673](https://github.com/ggml-org/llama.cpp/pull/22673), [PR 19493](https://github.com/ggml-org/llama.cpp/pull/19493), [report](https://hackmd.io/@thc1006/SJly6IE6Wx.md) | Guessing several tokens ahead; gains vary |
| [Server guide](https://github.com/ggml-org/llama.cpp/blob/master/tools/server/README.md) | Options |

Two rules follow. **Keep the tool list byte-for-byte the same for a mission. Add only at the end.** Naming one tool for a step is not possible in this build, so a bad call is rejected after the model picks it.

## What the projects agree on

| Lesson | Evidence | Icarus |
| --- | --- | --- |
| Short output is fast output | TypeFly | 80–90 % of a 2 s decision is writing the call |
| Code owns loops and long sequences | TypeFly; MCP harness: a server-owned 37.8 minute mission completed, a model-supervised one passed 3 of 9 | Composite skills such as `orbit` and `survey_count` |
| Look, act, look again beats one big plan | SPINE: plan-once took over twice the time | One decision at a time |
| Clear failure messages help | SPINE; BTGenBot-2 (+6 points); MCP harness (53–69 % recovery) | Tool results say what happened and what is measured |
| Models claim success too early | SPINE's only simulated failure; DroneCATS | Claims are checked against receipts |
| Small models need training on their tools | 9.2 to 72.7 % (SPINE); 0 to 31.2 % (DroneCATS) | Not done yet |
| A 4B model should not steer pixel by pixel | 6.2 % in DroneCATS | Tools are whole skills; ArduPilot steers |

## Ideas for Icarus

| Idea | From | Status |
| --- | --- | --- |
| Train the local model on Icarus's own corrected flights | SPINE, TinyAgent, DroneCATS | Best untried lever. Must be redone when the tools change |
| Failure results that list the allowed next steps | SPINE, BTGenBot-2 | Partly used, in search and empty-search results |
| Bounded repeats inside a skill | TypeFly, behaviour trees | Add only where logs show repeats |
| Leave out default values | TypeFly, Octopus v2 | Tested as a prompt instruction; not used ([Evaluation](EVALUATION.md#tried-and-not-used)) |
| Start flying while the model writes the next call | TypeFly | Saves about 2 % of mission time; not used |
| Compact call language | TypeFly | High risk without training |
| Show fewer tools per step | TinyAgent, RAG-MCP | Would empty the cache |
| Plan caching, code generation, behaviour trees | Several | More output, or they save a cost the cache already removes |
| Model flies the drone directly | CognitiveDrone, DroneCATS | Too large for the card; poor at 4B |

## Not checked

- Speed is not reported by SPINE, Taking Flight with Dialogue, PEACE, SRDrone, ROSA, ROS-LLM, AeroAgent, REAL or NeLV.
- DroneCATS, AERIS, BTGenBot-2 and PEACE are 2026 preprints.
- The MAVLink/MCP paper was read only in part; local-model names in it disagree, so only group results are used.
- TypeFly's text gives both 30 % and 34 % fewer tokens.
- No study was found that compares step-by-step with plan-first on robots using small models.
- Commercial drone products publish no architecture, model size or speed, so they are not compared.
