# Cascauder

### Local Roblox R15 Animation, Physics & AI Vision Toolkit

Cascauder is a free, open-source, locally running animation application designed specifically for Roblox Studio R15 animations.

It combines an interactive 3D animation viewer, a custom mathematical physics solver, animation inspection tools, Roblox Studio synchronization, and an MCP server that allows AI coding agents to see, analyse, solve, and export animations.

**No cloud service. No subscription. No Gemini API key required.** Connect an AI agent directly via MCP link, use your own optional Gemini API key in the browser, or run the built-in physics choreographer completely offline.

- **GitHub Repository:** https://github.com/AyanshShrivastava/cascauder
- **Live Web UI (GitHub Pages — static frontend only):** https://ayanshshrivastava.github.io/cascauder/
- **Local MCP Server Link (run `npm start` first):** `http://localhost:8501/mcp`

> **Why can't an AI agent connect to the GitHub Pages link directly?**
> GitHub Pages (`ayanshshrivastava.github.io/cascauder`) only serves static HTML/JS/CSS — it cannot run a Node.js backend or MCP server. To let AI agents connect via an MCP link, start Cascauder locally (`npm start`) and point your agent at `http://localhost:8501/mcp/antigravity` (or `/mcp/freebuff`, `/mcp/copilot`). If you need a **cloud** AI agent to reach it over the internet, expose port `8501` through a secure HTTPS tunnel (such as Cloudflare Tunnel or ngrok) and use `<tunnel-url>/mcp`.

---

## What is Cascauder?

Cascauder provides a local workspace for working with Roblox R15 animations.

It allows creators to preview animation sequences in a 3D viewport, inspect individual poses and easing curves, experiment with sparse blocking poses, solve animations using a custom physics engine, and export the resulting animation back into Roblox Studio.

Cascauder also includes an MCP server, allowing compatible AI agents to interact with the animation workspace and receive rendered visual feedback rather than relying entirely on textual animation data.

You can use Cascauder yourself without connecting any AI agent. AI integration is optional.

## Features

### Interactive 3D Animation Viewport
- Live 3D R15 character preview.
- Interactive camera controls and camera presets.
- Front, back, side, top and three-quarter views.
- Distinct left and right limb visualization.
- Forward-facing directional marker.
- Ground plane and animation orientation indicators.
- Real-time animation playback.
- Timeline with keyframe markers.

### Animation Inspection
- Live Pose & Easing Inspector.
- Individual joint rotation inspection.
- Exact animation pose sampling at timestamps.
- Roblox easing-style and easing-direction inspection.
- Animated-joint filtering.
- Keyframe timestamp inspection.
- Animation duration, looping and priority information.

### Custom Physics Solver

Cascauder includes its own TypeScript-based mathematical animation solver.

It implements:

| System | Purpose |
|---|---|
| Center of Mass (CoM) | Character mass and movement analysis |
| Zero Moment Point (ZMP) | Balance and stability calculations |
| Ballistic trajectories | Airborne motion and gravity arcs |
| Angular momentum | Rotation and airborne momentum calculations |
| Spring-damper dynamics | Secondary motion and follow-through |
| Two-bone inverse kinematics | Foot placement and foot pinning |
| Ground contact | Ground penetration correction |
| Head stabilization | Vestibular stabilization |
| CubicV2 reduction | Intelligent keyframe reduction |

The solver supports sparse blocking poses, including built-in leap-slash, vault-jump and walk-stride presets.

It can generate dense animation frames or use smart reduced CubicV2 keyframes.

The physics solver is a custom R15-specific mathematical model, not Roblox's runtime physics engine.

### Visual Feedback & Inspection

Cascauder includes dedicated visual inspection functionality for both humans and AI agents.

**Multi-Angle Contact Sheets**

The `get_contact_sheet` MCP tool generates one stitched PNG containing multiple animation timestamps and camera angles.

**Pause & Inspect**

The `pause_and_inspect` tool:
- Pauses an animation at an exact timestamp.
- Renders BEFORE, PAUSED TARGET and AFTER comparison frames.
- Returns exact active keyframes.
- Provides joint rotations and easing information.
- Reports angular velocities and sampled pose data.

This makes it easier to identify animation issues at specific moments.

### Roblox Studio Integration
- Live animation synchronization from Roblox Studio.
- Configurable rig and animation paths.
- Automatic synchronization.
- Generated Luau synchronization script.
- Export as a Roblox KeyframeSequence builder script.
- Export as `.rbxmx`.
- Dense and reduced animation export modes.

---

## Installation

### Requirements

- Node.js and npm.
- Google Chrome or Chromium for headless visual rendering.
- Roblox Studio for Roblox animation synchronization and exporting.

### 1. Clone the repository

```bash
git clone https://github.com/AyanshShrivastava/cascauder.git
cd cascauder
```

### 2. Install dependencies

```bash
npm install
```

### 3. Build the application

```bash
npm run build
```

### 4. Start Cascauder

```bash
npm start
```

Alternatively, use the included launcher:

```bash
./start.sh
```

On Windows, use a shell capable of running the Node.js commands directly.

### 5. Open the application

Visit:

http://localhost:8501

Keep the terminal running while using Cascauder.

---

## Browser Rendering Setup

Cascauder uses Playwright Core and headless Chromium with software WebGL rendering for MCP visual inspection.

Install Chrome or Chromium if it is not already available.

If Cascauder cannot automatically locate your browser, specify its executable path using `CHROME_PATH`.

macOS example:

```bash
export CHROME_PATH="/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
npm start
```

Windows PowerShell example:

```powershell
$env:CHROME_PATH="C:\Program Files\Google\Chrome\Application\chrome.exe"
npm start
```

The visual rendering tools require a working headless browser.

---

## Connecting Roblox Studio

Cascauder can synchronize Roblox R15 animation data from Roblox Studio into its local 3D viewer.

### Setup

1. Start Cascauder.
2. Open the application at `http://localhost:8501`.
3. Open **Connections & Configs**.
4. Configure the Roblox Studio sync settings.
5. Set your rig path and animation path.
6. Save the configuration.
7. Copy the generated Luau synchronization script.
8. Enable HTTP requests for your experience in Roblox Studio.
9. Run the script through the Studio Command Bar or a local Studio plugin.

The default configuration uses:

```text
Rig:
game.Workspace.Rig

Animation:
game.ReplicatedStorage.AnimSaves.ActiveAnimation

Sync endpoint:
http://localhost:8501/api/studio-sync
```

Change these paths to match your own project.

The generated script checks the selected KeyframeSequence first, then the configured animation path and rig path. Automatic synchronization is configurable.

---

### Ways to Generate & Fix Animations (No Gemini API Key Needed)

You do **not** need a Gemini API key to use AI with Cascauder. You have three options:

1. **Connect an AI Agent via MCP Link (Recommended — No API Key Required)**
   Start Cascauder locally (`npm start`) and give your AI agent the MCP URL (`http://localhost:8501/mcp/antigravity`). The connected agent can create, inspect, visually check with contact sheets, solve physics, fix poses, and export directly to Roblox Studio.
2. **Optional In-Browser Gemini API Key**
   Open the **Gemini Browser Connection** screen if you want standalone prompt-to-animation generation directly inside the browser without an MCP agent.
3. **Built-in Offline Physics Choreographer**
   Skip both MCP and API keys to build, edit, simulate, and export R15 animations offline.

---

## AI Agent Integration Through MCP

One of Cascauder's main capabilities is its built-in Model Context Protocol (Streamable HTTP) server.

Compatible AI agents connect directly to your running Cascauder MCP link — **replacing the need for a Gemini API key**.

Supported connection presets include:

- Google Antigravity (`http://localhost:8501/mcp/antigravity`)
- Freebuff (`http://localhost:8501/mcp/freebuff`)
- VS Code GitHub Copilot (`http://localhost:8501/mcp/copilot`)
- Generic Streamable HTTP MCP clients (`http://localhost:8501/mcp`)

### Connect an AI Agent (Local Link)

1. Start Cascauder locally: `npm start` (leave the terminal running).
2. Confirm the server is live by opening `http://localhost:8501/api/health`.
3. Open `http://localhost:8501` (or `https://ayanshshrivastava.github.io/cascauder/`) and open **MCP Hub / Connections & Configs**.
4. Select your AI agent tab and copy its generated MCP JSON config.
5. Paste/merge it into your agent's MCP config file and restart/refresh MCP connections.

### Connect a Cloud / Remote AI Agent (Public HTTPS Link)

Because `http://localhost:8501` only works on your own machine, cloud-hosted AI agents cannot reach `localhost` or the static GitHub Pages URL directly. To connect a remote agent with a link:

1. Start Cascauder locally: `npm start`.
2. Create a temporary HTTPS tunnel to port `8501` (for example with Cloudflare Tunnel: `cloudflared tunnel --url http://localhost:8501`, or `ngrok http 8501`).
3. Give the remote agent `https://<your-tunnel-domain>/mcp` as its Streamable HTTP MCP URL.
4. Close the tunnel when you're done.

Default MCP configuration locations:

| Agent | Configuration location |
|---|---|
| Antigravity | `~/.gemini/config/mcp_config.json` |
| Freebuff | `~/.agents/mcp.json` |
| VS Code Copilot | `.vscode/mcp.json` or the user-level `mcp.json` |

### Manual MCP Configuration

The following examples connect an agent to Cascauder's local server.

**Google Antigravity**

```json
{
  "mcpServers": {
    "cascauder": {
      "url": "http://localhost:8501/mcp/antigravity"
    }
  }
}
```

**Freebuff**

```json
{
  "mcpServers": {
    "cascauder": {
      "type": "http",
      "url": "http://localhost:8501/mcp/freebuff"
    }
  }
}
```

**VS Code GitHub Copilot**

```json
{
  "servers": {
    "cascauder": {
      "type": "http",
      "url": "http://localhost:8501/mcp/copilot"
    }
  }
}
```

Merge these entries into your existing configuration rather than replacing other MCP servers.

The built-in configuration hub is the recommended way to obtain the connection settings.

---

## MCP Tools

Cascauder currently provides the following MCP tools:

| Tool | Function |
|---|---|
| `get_animation_state` | Inspect animation metadata and keyframes |
| `sync_animation` | Send animation data to the live viewer |
| `get_contact_sheet` | Render multi-angle animation contact sheets |
| `pause_and_inspect` | Inspect animation at an exact timestamp |
| `set_playback` | Control animation playback and camera |
| `get_pose_at_timestamp` | Sample exact joint poses and easing |
| `get_studio_config` | Inspect Studio synchronization settings |
| `update_studio_config` | Update Studio synchronization settings |
| `solve_physics_animation` | Solve animations using sparse blocking poses |
| `analyze_animation_physics` | Analyse CoM, ZMP, momentum and contacts |
| `export_to_roblox_studio` | Export animation as Luau or RBXMX |

### Example AI Agent Workflow

An AI agent can:

1. Inspect the currently synchronized animation.
2. Read its keyframes and joint rotations.
3. Request a multi-angle contact sheet.
4. Pause at a problematic timestamp.
5. Analyse the movement and physics.
6. Generate or modify blocking poses.
7. Run the physics solver.
8. Inspect the resulting animation.
9. Export the resulting animation to Roblox Studio.

The MCP interface gives agents structured animation information and rendered visual feedback.

---

## Running Tests

Run the full test suite:

```bash
npm test
```

This builds the TypeScript application and runs the physics and end-to-end tests.

For development:

```bash
npm run dev
```

---

## Configuration

Cascauder supports configurable server settings through command-line arguments and environment variables.

| Option | Description |
|---|---|
| `--port` | HTTP and MCP server port |
| `--host` | Server bind address |
| `--data` | Persistent application data directory |

Environment variables:

```text
ANIM_PREVIEWER_PORT
ANIM_PREVIEWER_HOST
ANIM_PREVIEWER_DATA
CHROME_PATH
```

Use `Ctrl+C` to stop the server gracefully.

---

## Local-First Architecture

Cascauder runs as a local Node.js application.

Its architecture includes:

- Node.js and TypeScript backend.
- Express HTTP server.
- Three.js animation viewport.
- Custom R15 rig and easing implementation.
- Custom mathematical physics solver.
- Local persistent animation and configuration state.
- MCP Streamable HTTP server.
- Playwright-based headless visual renderer.

The application does not require a Cascauder cloud account or a hosted backend.

AI model usage is handled by the connected AI application and is subject to that provider's own usage limits and policies.

### Privacy and Safety

Cascauder is designed for local-first development. Remote/tunnel access is allowed by default so local bridges and HTTPS tunnels work out of the box; set `ANIM_PREVIEWER_LOCAL_ONLY=true` if you want to restrict incoming requests strictly to loopback (`127.0.0.1` / `::1`).

Do not leave an unauthenticated tunnel to your HTTP or MCP endpoints running publicly when not in use.

---

## Related Projects

### A2A — Local Peer-to-Peer AI Collaboration Hub

https://github.com/AyanshShrivastava/A2A

A2A allows multiple AI coding agents to collaborate through a shared local workspace with task management, resource locks, peer messaging, decisions, reviews and handoffs.

Cascauder and A2A are independent applications and can run simultaneously:

- Cascauder: `localhost:8501`
- A2A Hub: `127.0.0.1:4310`

Connect both to compatible agents to combine animation tooling with multi-agent collaboration.

---

## Contributing

Contributions, bug reports, suggestions and improvements are welcome.

Please open an issue to discuss significant changes before submitting a pull request.

When submitting changes, include relevant test results and reproduction steps for bug fixes.

---

**Cascauder — Local animation tooling with physics and AI vision for Roblox R15.**
