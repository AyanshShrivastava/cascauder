import { existsSync } from "node:fs";
import { chromium, type Browser, type Page } from "playwright-core";
import type { PreviewerStore } from "./store.js";
import type { CameraAngle, SyncedAnimation } from "./types.js";

function findChromeExecutable(): string | undefined {
  const candidates = [
    process.env.CHROME_PATH,
    "/ms-playwright/chromium_headless_shell-1247/chrome-headless-shell-linux64/chrome-headless-shell",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    "/Applications/Chromium.app/Contents/MacOS/Chromium",
    "/usr/bin/google-chrome",
    "/usr/bin/chromium",
  ].filter(Boolean) as string[];

  for (const path of candidates) {
    if (existsSync(path)) return path;
  }
  return undefined;
}

export interface ContactSheetRequest {
  animation: SyncedAnimation;
  timestamps: number[];
  angles: CameraAngle[];
  cellWidth?: number;
  cellHeight?: number;
  physicsReport?: import("./types.js").PhysicsReport | null;
  viewMode?: "physics" | "raw";
}

export interface PauseInspectRequest {
  animation: SyncedAnimation;
  timestamp: number;
  frameDelta: number;
  angle: CameraAngle;
  secondaryAngle?: CameraAngle;
  cellWidth?: number;
  cellHeight?: number;
  physicsReport?: import("./types.js").PhysicsReport | null;
  viewMode?: "physics" | "raw";
}

export interface RenderedImageResult {
  pngBase64: string;
  width: number;
  height: number;
  mimeType: "image/png";
}

export class VisionRenderer {
  private store: PreviewerStore;
  private getBaseUrl: () => string;
  private browser: Browser | null = null;
  private page: Page | null = null;
  private initPromise: Promise<Page> | null = null;
  private queue: Promise<unknown> = Promise.resolve();
  private closed = false;

  constructor(store: PreviewerStore, getBaseUrl: () => string) {
    this.store = store;
    this.getBaseUrl = getBaseUrl;
  }

  private async ensurePage(): Promise<Page> {
    if (this.closed) {
      throw new Error("VisionRenderer is closed");
    }
    if (this.page && !this.page.isClosed()) {
      return this.page;
    }
    if (this.initPromise) {
      return this.initPromise;
    }

    this.initPromise = (async () => {
      try {
        const executablePath = findChromeExecutable();
        this.browser = await chromium.launch({
          ...(executablePath ? { executablePath } : {}),
          headless: true,
          args: [
            "--no-sandbox",
            "--disable-setuid-sandbox",
            "--use-gl=angle",
            "--use-angle=swiftshader",
            "--enable-webgl",
            "--ignore-gpu-blocklist",
            "--disable-dev-shm-usage",
          ],
        });

        const context = await this.browser.newContext({
          viewport: { width: 1280, height: 900 },
          deviceScaleFactor: 1,
        });
        const page = await context.newPage();

        page.on("close", () => {
          if (this.page === page) {
            this.page = null;
          }
        });

        const url = `${this.getBaseUrl().replace(/\/+$/, "")}/render.html`;
        await page.goto(url, { waitUntil: "domcontentloaded", timeout: 20000 });
        await page.waitForFunction(
          () => Boolean((window as unknown as { __visionRendererReady?: boolean }).__visionRendererReady),
          { timeout: 15000 }
        );

        this.page = page;
        this.store.setHeadlessState("ready", null);
        return page;
      } catch (err) {
        this.store.setHeadlessState("error", (err as Error).message);
        throw err;
      } finally {
        this.initPromise = null;
      }
    })();

    return this.initPromise;
  }

  private enqueue<T>(fn: () => Promise<T>): Promise<T> {
    const next = this.queue.then(fn, fn);
    this.queue = next.catch(() => {});
    return next;
  }

  async renderContactSheet(
    req: ContactSheetRequest
  ): Promise<RenderedImageResult> {
    return this.enqueue(async () => {
      this.store.setHeadlessState("rendering", null);
      try {
        const page = await this.ensurePage();
        const enriched = {
          ...req,
          physicsReport: req.physicsReport ?? this.store.getPhysicsReport(),
          viewMode: req.viewMode ?? this.store.getFullState().activeViewMode,
        };
        const res = await page.evaluate(async (payload) => {
          const api = window as unknown as {
            __renderContactSheet: (p: unknown) => Promise<{
              dataUrl: string;
              width: number;
              height: number;
            }>;
          };
          return await api.__renderContactSheet(payload);
        }, enriched);

        const pngBase64 = res.dataUrl.replace(/^data:image\/png;base64,/, "");
        this.store.setHeadlessState("ready", null);
        return {
          pngBase64,
          width: res.width,
          height: res.height,
          mimeType: "image/png",
        };
      } catch (err) {
        this.store.setHeadlessState("error", (err as Error).message);
        throw err;
      }
    });
  }

  async renderPauseInspect(
    req: PauseInspectRequest
  ): Promise<RenderedImageResult> {
    return this.enqueue(async () => {
      this.store.setHeadlessState("rendering", null);
      try {
        const page = await this.ensurePage();
        const enriched = {
          ...req,
          physicsReport: req.physicsReport ?? this.store.getPhysicsReport(),
          viewMode: req.viewMode ?? this.store.getFullState().activeViewMode,
        };
        const res = await page.evaluate(async (payload) => {
          const api = window as unknown as {
            __renderPauseInspect: (p: unknown) => Promise<{
              dataUrl: string;
              width: number;
              height: number;
            }>;
          };
          return await api.__renderPauseInspect(payload);
        }, enriched);

        const pngBase64 = res.dataUrl.replace(/^data:image\/png;base64,/, "");
        this.store.setHeadlessState("ready", null);
        return {
          pngBase64,
          width: res.width,
          height: res.height,
          mimeType: "image/png",
        };
      } catch (err) {
        this.store.setHeadlessState("error", (err as Error).message);
        throw err;
      }
    });
  }

  async close(): Promise<void> {
    this.closed = true;
    try {
      if (this.page && !this.page.isClosed()) {
        await this.page.close().catch(() => {});
      }
      if (this.browser) {
        await this.browser.close().catch(() => {});
      }
    } finally {
      this.page = null;
      this.browser = null;
    }
  }
}
