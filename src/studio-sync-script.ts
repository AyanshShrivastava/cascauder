import type { StudioConfig } from "./types.js";

export function buildRobloxStudioSyncScript(
  config: StudioConfig,
  defaultEndpoint = "http://localhost:8501/api/studio-sync"
): string {
  const endpoint = config.syncEndpoint || defaultEndpoint;
  const intervalSec = Math.max(0.1, config.pollIntervalMs / 1000).toFixed(2);
  const rigPath = config.rigPath;
  const animPath = config.animationPath;

  return `-- Roblox Studio Live Animation Sync -> ${endpoint}
-- Paste into Roblox Studio Command Bar (or run inside a local Studio Plugin).
-- Requires: game:GetService("HttpService").HttpEnabled = true

local HttpService = game:GetService("HttpService")
local Selection = game:GetService("Selection")

local ENDPOINT = ${JSON.stringify(endpoint)}
local RIG_PATH = ${JSON.stringify(rigPath)}
local ANIM_PATH = ${JSON.stringify(animPath)}
local POLL_INTERVAL = ${intervalSec}
local AUTO_SYNC = ${config.autoSync ? "true" : "false"}

local function resolvePath(pathStr)
  local current = game
  for segment in string.gmatch(pathStr, "[^%.]+") do
    if segment ~= "game" then
      local ok, child = pcall(function()
        return current:FindFirstChild(segment) or current:GetService(segment)
      end)
      if not ok or not child then return nil end
      current = child
    end
  end
  return current
end

local function findKeyframeSequence()
  -- Prefer explicitly selected KeyframeSequence in Studio Explorer if active
  for _, inst in ipairs(Selection:Get()) do
    if inst:IsA("KeyframeSequence") then
      return inst
    end
  end
  local target = resolvePath(ANIM_PATH)
  if target and target:IsA("KeyframeSequence") then
    return target
  end
  local rig = resolvePath(RIG_PATH)
  if rig then
    local seq = rig:FindFirstChildWhichIsA("KeyframeSequence", true)
    if seq then return seq end
  end
  return nil
end

local function cframeToQuaternion(cf)
  local _, _, _, m00, m01, m02, m10, m11, m12, m20, m21, m22 = cf:GetComponents()
  local trace = m00 + m11 + m22
  local qw, qx, qy, qz
  if trace > 0 then
    local s = math.sqrt(trace + 1.0) * 2
    qw = 0.25 * s
    qx = (m21 - m12) / s
    qy = (m02 - m20) / s
    qz = (m10 - m01) / s
  elseif (m00 > m11) and (m00 > m22) then
    local s = math.sqrt(1.0 + m00 - m11 - m22) * 2
    qw = (m21 - m12) / s
    qx = 0.25 * s
    qy = (m01 + m10) / s
    qz = (m02 + m20) / s
  elseif m11 > m22 then
    local s = math.sqrt(1.0 + m11 - m00 - m22) * 2
    qw = (m02 - m20) / s
    qx = (m01 + m10) / s
    qy = 0.25 * s
    qz = (m12 + m21) / s
  else
    local s = math.sqrt(1.0 + m22 - m00 - m11) * 2
    qw = (m10 - m01) / s
    qx = (m02 + m20) / s
    qy = (m12 + m21) / s
    qz = 0.25 * s
  end
  return { qx, qy, qz, qw }
end

local function collectPoses(parent, list)
  for _, child in ipairs(parent:GetChildren()) do
    if child:IsA("Pose") then
      local cf = child.CFrame
      local rx, ry, rz = cf:ToEulerAnglesXYZ()
      table.insert(list, {
        joint = child.Name,
        position = { cf.Position.X, cf.Position.Y, cf.Position.Z },
        rotationRad = { rx, ry, rz },
        quaternion = cframeToQuaternion(cf),
        easingStyle = child.EasingStyle.Name,
        easingDirection = child.EasingDirection.Name,
        weight = child.Weight,
      })
      collectPoses(child, list)
    end
  end
end

local function serializeSequence(seq)
  local keyframes = {}
  local maxTime = 0
  for _, kf in ipairs(seq:GetKeyframes()) do
    local poses = {}
    collectPoses(kf, poses)
    if kf.Time > maxTime then maxTime = kf.Time end
    table.insert(keyframes, {
      time = kf.Time,
      name = kf.Name,
      poses = poses,
    })
  end
  return {
    name = seq.Name,
    duration = math.max(0.05, maxTime),
    loop = seq.Loop,
    priority = seq.Priority.Name,
    source = "Roblox Studio (" .. seq:GetFullName() .. ")",
    keyframes = keyframes,
  }
end

local lastDigest = ""
local function pushOnce()
  local seq = findKeyframeSequence()
  if not seq then
    warn("[AnimPreviewer] No KeyframeSequence found at " .. ANIM_PATH)
    return
  end
  local payload = HttpService:JSONEncode(serializeSequence(seq))
  if payload == lastDigest then return end
  local ok, err = pcall(function()
    HttpService:PostAsync(ENDPOINT, payload, Enum.HttpContentType.ApplicationJson)
  end)
  if ok then
    lastDigest = payload
    print("[AnimPreviewer] Synced " .. seq.Name .. " to " .. ENDPOINT)
  else
    warn("[AnimPreviewer] Sync error: " .. tostring(err))
  end
end

pushOnce()
if AUTO_SYNC then
  _G.__AnimPreviewerSyncActive = false
  task.wait(0.05)
  _G.__AnimPreviewerSyncActive = true
  task.spawn(function()
    while _G.__AnimPreviewerSyncActive do
      pushOnce()
      task.wait(POLL_INTERVAL)
    end
  end)
  print("[AnimPreviewer] Live Studio sync running every " .. tostring(POLL_INTERVAL) .. "s")
end
`;
}

export function buildAgentMcpConfigs(baseUrl: string) {
  const clean = baseUrl.replace(/\/+$/, "");
  const studioCommand =
    "/Users/ayansh/Applications/RobloxStudio.app/Contents/MacOS/StudioMCP";

  const makeEntry = (
    client: "antigravity" | "freebuff" | "copilot" | "stdio",
    includeStudio: boolean
  ) => {
    if (client === "antigravity") {
      return {
        mcpServers: {
          cascauder: {
            url: `${clean}/mcp/antigravity`,
          },
          ...(includeStudio
            ? {
                Roblox_Studio: {
                  command: studioCommand,
                },
              }
            : {}),
        },
      };
    }

    if (client === "freebuff") {
      return {
        mcpServers: {
          cascauder: {
            type: "http",
            url: `${clean}/mcp/freebuff`,
          },
          ...(includeStudio
            ? {
                Roblox_Studio: {
                  type: "stdio",
                  command: studioCommand,
                  args: [],
                },
              }
            : {}),
        },
      };
    }

    if (client === "stdio") {
      return {
        mcpServers: {
          cascauder: {
            command: "node",
            args: [
              "<PATH_TO_CASCAUDER>/dist/src/stdio-bridge.js",
              "--url",
              `${clean}/mcp`,
              "--agent",
              "antigravity",
            ],
          },
        },
      };
    }

    return {
      servers: {
        cascauder: {
          type: "http",
          url: `${clean}/mcp/copilot`,
        },
        ...(includeStudio
          ? {
              Roblox_Studio: {
                transport: "stdio",
                command: studioCommand,
              },
            }
          : {}),
      },
    };
  };

  return {
    baseUrl: clean,
    clients: {
      antigravity: {
        name: "Google Antigravity",
        configPath: "~/.gemini/config/mcp_config.json",
        withoutStudio: makeEntry("antigravity", false),
        withStudio: makeEntry("antigravity", true),
      },
      freebuff: {
        name: "Cursor / Claude / Freebuff",
        configPath: "~/.agents/mcp.json (or project .mcp.json)",
        withoutStudio: makeEntry("freebuff", false),
        withStudio: makeEntry("freebuff", true),
      },
      copilot: {
        name: "VS Code GitHub Copilot",
        configPath:
          "~/Library/Application Support/Code/User/mcp.json (or .vscode/mcp.json)",
        withoutStudio: makeEntry("copilot", false),
        withStudio: makeEntry("copilot", true),
      },
      stdio: {
        name: "Stdio Bridge",
        configPath: "For stdio-only MCP clients",
        withoutStudio: makeEntry("stdio", false),
        withStudio: makeEntry("stdio", false),
      },
    },
  };
}
