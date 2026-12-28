import { useEffect, useMemo, useRef, useState } from "react";
import { evaluateSuccess, nextUnlocked, type SuccessRule } from "./game/score";
import { mountMission } from "./scene/mission";
import { loadSloshModule, runTwin, type WasmModule } from "./wasm";

type Control = {
  key: string;
  label: string;
  min?: number;
  max?: number;
  step?: number;
  type?: string;
  options?: string[];
};

type Scenario = {
  id: string;
  stage: string;
  title: string;
  engine: "process" | "slosh";
  briefing: string;
  equations: string[];
  sources: string[];
  controls: Control[];
  defaults: Record<string, unknown>;
  reference: Record<string, unknown>;
  success: SuccessRule;
  feedback: string;
};

type Attempt = {
  id: number;
  scenarioId: string;
  request: Record<string, unknown>;
  result: Record<string, unknown>;
  passed: boolean;
};

function series(result: Record<string, unknown>, engine: string): { t: number; y: number; y2: number }[] {
  const samples = (result.samples as Record<string, number>[]) ?? [];
  return samples.map((sample) => ({
    t: sample.t_s,
    y: engine === "process" ? sample.primary : sample.phi1_rad,
    y2: engine === "process" ? sample.secondary : sample.pitch_rad,
  }));
}

function drawPlot(
  canvas: HTMLCanvasElement,
  target: { t: number; y: number }[],
  attempt: { t: number; y: number }[],
) {
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#08131b";
  ctx.fillRect(0, 0, w, h);
  const all = [...target, ...attempt];
  if (all.length === 0) return;
  const tMax = Math.max(...all.map((p) => p.t), 1);
  const ys = all.map((p) => p.y);
  const yMin = Math.min(...ys);
  const yMax = Math.max(...ys);
  const span = Math.max(yMax - yMin, 1e-6);
  const mapX = (t: number) => 28 + (t / tMax) * (w - 40);
  const mapY = (y: number) => h - 18 - ((y - yMin) / span) * (h - 32);
  const stroke = (pts: { t: number; y: number }[], color: string) => {
    ctx.beginPath();
    pts.forEach((p, i) => {
      const x = mapX(p.t);
      const y = mapY(p.y);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.stroke();
  };
  stroke(target, "#7ec8c3");
  stroke(attempt, "#e0b15a");
  ctx.fillStyle = "#93a4b3";
  ctx.font = "12px sans-serif";
  ctx.fillText("time (s)", w - 78, h - 4);
  ctx.fillText("value", 4, 14);
  ctx.fillStyle = "#7ec8c3";
  ctx.fillText("target", 48, 14);
  ctx.fillStyle = "#e0b15a";
  ctx.fillText("attempt", 100, 14);
}

export function App() {
  const [scenarios, setScenarios] = useState<Scenario[]>([]);
  const [activeId, setActiveId] = useState<string>("");
  const [values, setValues] = useState<Record<string, unknown>>({});
  const [mod, setMod] = useState<WasmModule | null>(null);
  const [target, setTarget] = useState<Record<string, unknown> | null>(null);
  const [attempt, setAttempt] = useState<Attempt | null>(null);
  const [history, setHistory] = useState<Attempt[]>([]);
  const [completed, setCompleted] = useState<string[]>([]);
  const [error, setError] = useState<string>("");
  const [busy, setBusy] = useState(false);
  const mountRef = useRef<HTMLDivElement>(null);
  const attemptSeq = useRef(1);
  const plotRef = useRef<HTMLCanvasElement>(null);
  const sampleRef = useRef<Record<string, number> | null>(null);
  const stageRef = useRef("1");

  const active = scenarios.find((scenario) => scenario.id === activeId) ?? null;
  stageRef.current = active?.stage ?? "1";
  const playback = (attempt?.result.samples as Record<string, number>[] | undefined) ?? [];
  sampleRef.current = playback.length ? playback[playback.length - 1] : null;
  const order = useMemo(() => scenarios.map((scenario) => scenario.id), [scenarios]);
  const unlocked = nextUnlocked(completed, order);

  useEffect(() => {
    fetch("/scenarios.json")
      .then((response) => response.json())
      .then((data: { scenarios: Scenario[] }) => {
        setScenarios(data.scenarios);
        const preview = new URLSearchParams(window.location.search).get("stage");
        const chosen = data.scenarios.find((scenario) => scenario.id === preview) ?? data.scenarios[0];
        setActiveId(chosen?.id ?? "");
        setValues(data.scenarios[0]?.defaults ?? {});
      })
      .catch((err: Error) => setError(err.message));
    loadSloshModule().then(setMod).catch((err: Error) => setError(err.message));
  }, []);

  useEffect(() => {
    if (!active) return;
    setValues({ ...active.defaults });
    setAttempt(null);
    setTarget(null);
  }, [activeId]);

  useEffect(() => {
    if (!mod || !active) return;
    try {
      setTarget(runTwin(mod, active.reference));
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    }
  }, [mod, active]);

  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;
    return mountMission(
      mount,
      () => sampleRef.current,
      () => stageRef.current,
    );
  }, []);

  useEffect(() => {
    if (!plotRef.current || !target || !active) return;
    const targetSeries = series(target, active.engine);
    const attemptSeries = attempt ? series(attempt.result, active.engine) : [];
    drawPlot(plotRef.current, targetSeries, attemptSeries);
  }, [target, attempt, active]);

  const runAttempt = () => {
    if (!mod || !active) return;
    setBusy(true);
    setError("");
    try {
      const request = { ...active.defaults, ...values };
      const result = runTwin(mod, request);
      const passed = evaluateSuccess(result, active.success);
      const record: Attempt = {
        id: attemptSeq.current++,
        scenarioId: active.id,
        request,
        result,
        passed,
      };
      setAttempt(record);
      setHistory((prev) => [record, ...prev].slice(0, 12));
      if (passed) setCompleted((prev) => (prev.includes(active.id) ? prev : [...prev, active.id]));
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="app">
      <header className="top">
        <div>
          <h1>Propellant Transfer Twin</h1>
          <p>
            Recreate each stage of an in-orbit cryogenic transfer. The docked slosh cases use the
            same C++ pendulum model compiled to WebAssembly. Other stages use labeled lumped models.
          </p>
        </div>
        <div className="badge">Not flight-qualified. No agency endorsement.</div>
      </header>
      <div className="layout">
        <label className="stage-picker">
          Stage
          <select value={activeId} onChange={(event) => setActiveId(event.target.value)}>
            {scenarios.map((scenario) => (
              <option key={scenario.id} value={scenario.id} disabled={!unlocked.includes(scenario.id) && scenario.id !== activeId}>
                Stage {scenario.stage}: {scenario.title}
              </option>
            ))}
          </select>
        </label>
        <nav className="rail">
          {scenarios.map((scenario) => (
            <button
              key={scenario.id}
              className={scenario.id === activeId ? "active" : ""}
              disabled={!unlocked.includes(scenario.id) && scenario.id !== activeId}
              onClick={() => setActiveId(scenario.id)}
            >
              Stage {scenario.stage}
              <small>{scenario.title}</small>
            </button>
          ))}
        </nav>
        <div className="main">
          <div className="stage" ref={mountRef}>
            <div className="telemetry">
              {(() => {
                const last = sampleRef.current;
                return (
                  <>
                    <span>Bond {last?.bond1 != null ? last.bond1.toFixed(2) : "—"}</span>
                    <span>Dock load {last?.lateral_load_n != null ? `${last.lateral_load_n.toFixed(1)} N` : "—"}</span>
                    <span>Slosh {last?.phi1_rad != null ? `${(last.phi1_rad * 57.3).toFixed(2)} deg` : "—"}</span>
                    <span>Fill {last?.fill1 != null ? `${(last.fill1 * 100).toFixed(1)} %` : "—"}</span>
                    <span>Propellant {attempt?.result.transferred_kg != null ? `${Number(attempt.result.transferred_kg).toFixed(0)} kg` : attempt?.result.metric_b != null ? `${Number(attempt.result.metric_b).toFixed(2)}` : "—"}</span>
                  </>
                );
              })()}
            </div>
            <button className="primary mobile-run" onClick={runAttempt} disabled={!mod || busy}>
              Run attempt
            </button>
            <div className="banner">
              Representative vehicles. Liquid and pendulum follow the latest run. No idle sway before a run.
            </div>
          </div>
          <section className="panel">
            {active && (
              <>
                <h2>
                  Stage {active.stage}: {active.title}
                </h2>
                <div className="row sticky-run">
                  <button className="primary" onClick={runAttempt} disabled={!mod || busy}>
                    Run attempt
                  </button>
                  <button onClick={() => setValues({ ...active.defaults })}>Reset inputs</button>
                </div>
                {attempt && (
                  <div className={attempt.passed ? "status good" : "status bad"}>
                    {attempt.passed ? "Tolerances met. Next stage unlocked." : `Not yet. ${active.feedback}`}
                  </div>
                )}
                <canvas className="plot" ref={plotRef} width={640} height={180} />
                <p>{active.briefing}</p>
                {active.equations.map((equation) => (
                  <div className="eq" key={equation}>
                    {equation}
                  </div>
                ))}
                <p>Sources: {active.sources.join("; ")}</p>
                <div className="controls">
                  {active.controls.map((control) => (
                    <label key={control.key}>
                      {control.label}
                      {control.type === "choice" ? (
                        <select
                          value={String(values[control.key] ?? "")}
                          onChange={(event) => setValues((prev) => ({ ...prev, [control.key]: event.target.value }))}
                        >
                          {(control.options ?? []).map((option) => (
                            <option key={option}>{option}</option>
                          ))}
                        </select>
                      ) : (
                        <input
                          type="range"
                          min={control.min}
                          max={control.max}
                          step={control.step}
                          value={Number(values[control.key] ?? 0)}
                          onChange={(event) =>
                            setValues((prev) => ({ ...prev, [control.key]: Number(event.target.value) }))
                          }
                        />
                      )}
                      <span>{String(values[control.key] ?? "")}</span>
                    </label>
                  ))}
                </div>
                <div className="hud">
                  {(() => {
                    const samples = (attempt?.result.samples as Record<string, number>[] | undefined) ?? [];
                    const last = samples[samples.length - 1];
                    const bond = Number(attempt?.result.metric_c ?? last?.bond1 ?? 0);
                    return (
                      <>
                        <span>Bond {bond ? bond.toFixed(2) : "—"}</span>
                        <span>Slosh {last && "phi1_rad" in last ? `${(last.phi1_rad * 57.3).toFixed(2)} deg` : "—"}</span>
                        <span>Dock load {attempt?.result.peak_lateral_load_n != null ? `${Number(attempt.result.peak_lateral_load_n).toFixed(1)} N` : "—"}</span>
                        <span>Fill {last && "fill1" in last ? last.fill1.toFixed(3) : "—"}</span>
                      </>
                    );
                  })()}
                </div>
                <div className="row">
                  <button className="primary" onClick={runAttempt} disabled={!mod || busy}>
                    Run attempt
                  </button>
                  <button onClick={() => setValues({ ...active.defaults })}>Reset inputs</button>
                  <button
                    onClick={() => {
                      if (attempt) setValues({ ...attempt.request });
                    }}
                  >
                    Duplicate last
                  </button>
                </div>
                {error && <div className="status bad">{error}</div>}
                <div className="history">
                  Target trace in teal, your attempt in amber.
                  {history
                    .filter((item) => item.scenarioId === active.id)
                    .map((item) => (
                      <div key={item.id}>
                        Attempt {item.id}: {item.passed ? "passed" : "retry"}
                      </div>
                    ))}
                </div>
              </>
            )}
          </section>
        </div>
      </div>
    </div>
  );
}
