#!/usr/bin/env node
import { existsSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { startPreviewerServer } from "./server.js";

const __dirname = dirname(fileURLToPath(import.meta.url));
const projectRoot = existsSync(resolve(__dirname, "..", "package.json"))
  ? resolve(__dirname, "..")
  : resolve(__dirname, "..", "..");

function parseArgs(argv: string[]) {
  let port = Number(process.env.ANIM_PREVIEWER_PORT ?? process.env.PORT ?? 8501);
  let host = process.env.ANIM_PREVIEWER_HOST ?? "0.0.0.0";
  let dataDir =
    process.env.ANIM_PREVIEWER_DATA ?? resolve(projectRoot, "data");

  for (let i = 0; i < argv.length; i++) {
    const arg = argv[i];
    if ((arg === "--port" || arg === "-p") && argv[i + 1]) {
      port = Number(argv[++i]);
    } else if ((arg === "--host" || arg === "-H") && argv[i + 1]) {
      host = argv[++i];
    } else if ((arg === "--data" || arg === "-d") && argv[i + 1]) {
      dataDir = resolve(argv[++i]);
    } else if (arg === "--help" || arg === "-h") {
      console.log(`roblox-anim-previewer — Roblox Studio Live R15 Previewer & Vision MCP Hub

Usage:
  node dist/src/cli.js [options]

Options:
  -p, --port <number>   HTTP + MCP port (default: 8501)
  -H, --host <addr>     Bind host (default: dual-stack localhost + 127.0.0.1)
  -d, --data <dir>      Persistence directory (default: ./data)
  -h, --help            Show help
`);
      process.exit(0);
    }
  }

  return { port, host, dataDir };
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  const running = await startPreviewerServer({
    port: opts.port,
    host: opts.host,
    dataDir: opts.dataDir,
  });

  console.log("");
  console.log("  Roblox Studio Live R15 Animation Previewer & Vision MCP Hub");
  console.log(`  Web Viewer UI  : ${running.baseUrl}`);
  console.log(`  MCP Endpoint   : ${running.baseUrl}/mcp`);
  console.log(`  MCP Antigravity: ${running.baseUrl}/mcp/antigravity`);
  console.log(`  MCP Freebuff   : ${running.baseUrl}/mcp/freebuff`);
  console.log(`  MCP Copilot    : ${running.baseUrl}/mcp/copilot`);
  console.log(`  MCP Connections: ${running.baseUrl}/api/connections`);
  console.log(`  Studio Sync API: ${running.baseUrl}/api/studio-sync`);
  console.log(`  Data Directory : ${opts.dataDir}`);
  console.log("");
  console.log("  Press Ctrl+C to stop cleanly.");

  const shutdown = async () => {
    console.log("\n[roblox-anim-previewer] Shutting down...");
    await running.close();
    process.exit(0);
  };

  process.on("SIGINT", shutdown);
  process.on("SIGTERM", shutdown);
}

main().catch((err) => {
  console.error("[roblox-anim-previewer] Failed to start:", err);
  process.exit(1);
});
