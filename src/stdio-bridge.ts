#!/usr/bin/env node
import { StdioServerTransport } from "@modelcontextprotocol/sdk/server/stdio.js";
import { Client } from "@modelcontextprotocol/sdk/client/index.js";
import { StreamableHTTPClientTransport } from "@modelcontextprotocol/sdk/client/streamableHttp.js";
import { McpServer } from "@modelcontextprotocol/sdk/server/mcp.js";
import {
  CallToolRequestSchema,
  ListResourcesRequestSchema,
  ListToolsRequestSchema,
  ReadResourceRequestSchema,
} from "@modelcontextprotocol/sdk/types.js";

function parseArgs(argv: string[]) {
  let url = process.env.PREVIEWER_MCP_URL || "http://localhost:8501/mcp";
  let agent = process.env.PREVIEWER_AGENT_ID;
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === "--url" && argv[i + 1]) url = argv[++i];
    else if (argv[i] === "--agent" && argv[i + 1]) agent = argv[++i];
  }
  if (agent && !url.endsWith(`/${agent}`)) {
    url = `${url.replace(/\/+$/, "")}/${agent}`;
  }
  return { url, agent };
}

async function main() {
  const { url, agent } = parseArgs(process.argv.slice(2));
  const remoteClient = new Client({
    name: `anim-previewer-stdio${agent ? `-${agent}` : ""}`,
    version: "1.0.0",
  });
  await remoteClient.connect(new StreamableHTTPClientTransport(new URL(url)));

  const localServer = new McpServer(
    { name: "roblox-anim-vision-stdio-bridge", version: "1.0.0" },
    { capabilities: { tools: {}, resources: {} } }
  );

  localServer.server.setRequestHandler(ListToolsRequestSchema, (req) =>
    remoteClient.listTools(req.params)
  );
  localServer.server.setRequestHandler(CallToolRequestSchema, (req) =>
    remoteClient.callTool(req.params)
  );
  localServer.server.setRequestHandler(ListResourcesRequestSchema, (req) =>
    remoteClient.listResources(req.params)
  );
  localServer.server.setRequestHandler(ReadResourceRequestSchema, (req) =>
    remoteClient.readResource(req.params)
  );

  await localServer.connect(new StdioServerTransport());

  const shutdown = async () => {
    await localServer.close().catch(() => {});
    await remoteClient.close().catch(() => {});
    process.exit(0);
  };
  process.on("SIGINT", shutdown);
  process.on("SIGTERM", shutdown);
}

main().catch((err) => {
  console.error("roblox-anim-previewer stdio bridge failed:", err);
  process.exit(1);
});
