# Roblox Studio Live Animation Previewer & Vision MCP Hub

A 100% local web application and MCP server running on **`http://localhost:8501`** that gives **Google Antigravity**, **Freebuff**, and **VS Code GitHub Copilot** live 3D visual inspection of Roblox Studio R15 animations.

## Launch Command

```bash
/Users/ayansh/.gemini/antigravity/scratch/roblox-anim-previewer/start.sh
```

Or via npm:

```bash
npm start --prefix /Users/ayansh/.gemini/antigravity/scratch/roblox-anim-previewer
```

## Key Features
- **Interactive 3D R15 Viewport (`http://localhost:8501`)**: Color-coded Left (blue/cyan) vs Right (orange/crimson) limbs, glowing `-Z` front visor, ground plane + directional marker, OrbitControls, camera presets, timeline scrubber with keyframe markers, and live Pose & Easing Inspector.
- **Quota-Friendly Multi-Angle Contact Sheet (`get_contact_sheet`)**: Renders one single stitched PNG showing key timestamps across Front, Side, and 3/4 views with baked labels.
- **Surgical Pause-and-Inspect (`pause_and_inspect`)**: Freezes the live viewer at a target timestamp, renders a 3-frame `BEFORE / PAUSED TARGET / AFTER` comparison PNG, and returns exact active keyframes, Roblox easing curves (`Linear`, `Constant`, `CubicV2`, legacy `Cubic`, `Sine`, `Elastic`, `Bounce`, etc.), alpha values, angular velocities, and 3D joint rotations.
- **Built-In Connections & Configs Hub**: Copyable MCP JSON configs for Antigravity, Freebuff, and VS Code Copilot (with toggle to include Roblox Studio's built-in `StudioMCP`) plus an editable Studio sync JSON box that generates a pre-filled Luau Studio sync script.
