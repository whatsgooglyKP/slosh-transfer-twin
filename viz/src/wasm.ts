export type WasmModule = {
  ccall: (name: string, ret: string, args: string[], values: unknown[]) => number;
  UTF8ToString: (ptr: number) => string;
};

declare global {
  interface Window {
    createSloshModule?: (opts?: Record<string, unknown>) => Promise<WasmModule>;
  }
}

let modulePromise: Promise<WasmModule> | null = null;

export function loadSloshModule(): Promise<WasmModule> {
  if (!modulePromise) {
    modulePromise = new Promise((resolve, reject) => {
      const script = document.createElement("script");
      script.src = "/wasm/slosh.js";
      script.onload = () => {
        if (!window.createSloshModule) {
          reject(new Error("WASM factory missing"));
          return;
        }
        window.createSloshModule({ locateFile: (file: string) => `/wasm/${file}` }).then(resolve, reject);
      };
      script.onerror = () => reject(new Error("Failed to load slosh WASM"));
      document.body.appendChild(script);
    });
  }
  return modulePromise;
}

export function runTwin(mod: WasmModule, request: Record<string, unknown>): Record<string, unknown> {
  const ptr = mod.ccall("slosh_run_json", "number", ["string"], [JSON.stringify(request)]);
  const text = mod.UTF8ToString(ptr);
  const parsed = JSON.parse(text) as Record<string, unknown>;
  if (typeof parsed.error === "string") {
    throw new Error(parsed.error);
  }
  return parsed;
}
