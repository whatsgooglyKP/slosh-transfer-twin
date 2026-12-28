import { useEffect, useMemo, useRef, useState } from "react";
import * as THREE from "three";
import { evaluateSuccess, nextUnlocked, type SuccessRule } from "./game/score";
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

  const active = scenarios.find((scenario) => scenario.id === activeId) ?? null;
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
    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#050b10");
    const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 100);
    camera.position.set(10.5, 1.6, 12.5);
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    mount.appendChild(renderer.domElement);
    const resize = () => {
      const width = mount.clientWidth;
      const height = mount.clientHeight;
      camera.aspect = width / Math.max(height, 1);
      camera.updateProjectionMatrix();
      renderer.setSize(width, height);
    };
    resize();
    const hemi = new THREE.HemisphereLight(0xb9d7ff, 0x1a140c, 1.1);
    scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 1.4);
    key.position.set(4, 8, 3);
    scene.add(key);

    const steel = (color: number, metal = 0.72) =>
      new THREE.MeshStandardMaterial({ color, metalness: metal, roughness: 0.32 });
    const makeShip = (kind: "tanker" | "depot", y: number) => {
      const group = new THREE.Group();
      const radius = kind === "tanker" ? 0.62 : 0.78;
      const height = kind === "tanker" ? 3.6 : 2.8;
      const body = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, height, 36), steel(kind === "tanker" ? 0xc5ced6 : 0x9aa7b2));
      const skirt = new THREE.Mesh(new THREE.CylinderGeometry(radius * 1.05, radius * 1.12, 0.45, 28), steel(0x6d7780, 0.55));
      skirt.position.y = -height / 2 - 0.1;
      const nose = new THREE.Mesh(new THREE.ConeGeometry(radius, kind === "tanker" ? 1.15 : 0.7, 32), steel(0xe7eef4, 0.4));
      nose.position.y = height / 2 + (kind === "tanker" ? 0.5 : 0.28);
      const collar = new THREE.Mesh(new THREE.TorusGeometry(radius * 0.55, 0.05, 10, 28), steel(0xd7b56a, 0.6));
      collar.rotation.x = Math.PI / 2;
      collar.position.y = kind === "tanker" ? height / 2 : -height / 2;
      const tank = new THREE.Mesh(
        new THREE.CylinderGeometry(radius * 0.78, radius * 0.78, height * 0.55, 28, 1, true),
        new THREE.MeshStandardMaterial({ color: 0x8fd4cf, transparent: true, opacity: 0.22, side: THREE.DoubleSide }),
      );
      const liquid = new THREE.Mesh(
        new THREE.CylinderGeometry(radius * 0.74, radius * 0.74, height * 0.28, 28),
        new THREE.MeshStandardMaterial({ color: 0x3aa0c8, transparent: true, opacity: 0.55 }),
      );
      liquid.position.y = -height * 0.08;
      const surface = new THREE.Mesh(
        new THREE.CircleGeometry(radius * 0.74, 28),
        new THREE.MeshStandardMaterial({ color: 0xb9f0ff, transparent: true, opacity: 0.7, side: THREE.DoubleSide }),
      );
      surface.rotation.x = Math.PI / 2;
      surface.position.y = height * 0.06;
      const bob = new THREE.Mesh(new THREE.SphereGeometry(0.09, 16, 16), steel(0xe0b15a, 0.3));
      bob.position.set(0, -0.15, 0);
      const plume = new THREE.Mesh(
        new THREE.ConeGeometry(0.12, 0.7, 12),
        new THREE.MeshBasicMaterial({ color: 0x9ad7ff, transparent: true, opacity: 0.0 }),
      );
      plume.position.y = -height / 2 - 0.55;
      plume.rotation.x = Math.PI;
      group.add(body, skirt, nose, collar, tank, liquid, surface, bob, plume);
      group.position.y = y;
      group.userData = { bob, surface, liquid, plume };
      return group;
    };
    const lower = makeShip("tanker", -1.7);
    const upper = makeShip("depot", 2.15);
    const earth = new THREE.Mesh(
      new THREE.SphereGeometry(8, 32, 24),
      new THREE.MeshStandardMaterial({ color: 0x1d4f78, roughness: 0.8 }),
    );
    earth.position.set(-6, -9, -10);
    scene.add(earth);
    scene.add(lower, upper);
    const dock = new THREE.Mesh(
      new THREE.TorusGeometry(0.42, 0.05, 10, 28),
      new THREE.MeshStandardMaterial({ color: 0xe0b15a }),
    );
    dock.rotation.x = Math.PI / 2;
    dock.position.y = 0.4;
    scene.add(dock);
    const stars = new THREE.BufferGeometry();
    const positions = new Float32Array(600);
    for (let i = 0; i < positions.length; i += 1) positions[i] = (Math.random() - 0.5) * 40;
    stars.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    scene.add(new THREE.Points(stars, new THREE.PointsMaterial({ color: 0x9fb4c6, size: 0.04 })));

    let frame = 0;
    let raf = 0;
    const tick = () => {
      frame += 0.01;
      const samples = (attempt?.result.samples as Record<string, number>[] | undefined) ?? [];
      const sample = samples.length ? samples[Math.floor(frame * 8) % samples.length] : null;
      if (sample && "theta1" in sample) {
        lower.rotation.z = sample.theta1;
        upper.rotation.z = sample.theta2;
        (lower.userData.bob as THREE.Mesh).position.x = Math.sin(sample.phi1_rad) * 0.42;
        (upper.userData.bob as THREE.Mesh).position.x = Math.sin(sample.phi2_rad) * 0.42;
        (lower.userData.surface as THREE.Mesh).rotation.z = sample.phi1_rad;
        (upper.userData.surface as THREE.Mesh).rotation.z = sample.phi2_rad;
        ((lower.userData.plume as THREE.Mesh).material as THREE.MeshBasicMaterial).opacity = 0.55;
        ((upper.userData.plume as THREE.Mesh).material as THREE.MeshBasicMaterial).opacity = 0.35;
      } else {
        lower.rotation.z = 0;
        upper.rotation.z = 0;
        ((lower.userData.plume as THREE.Mesh).material as THREE.MeshBasicMaterial).opacity = 0;
        ((upper.userData.plume as THREE.Mesh).material as THREE.MeshBasicMaterial).opacity = 0;
      }
      camera.lookAt(0, 0.4, 0);
      renderer.render(scene, camera);
      raf = requestAnimationFrame(tick);
    };
    tick();
    window.addEventListener("resize", resize);
    return () => {
      cancelAnimationFrame(raf);
      window.removeEventListener("resize", resize);
      renderer.dispose();
      mount.removeChild(renderer.domElement);
    };
  }, [attempt]);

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
            <div className="banner">
              Representative vehicles. Pendulum overlay follows the latest slosh run when that engine is used.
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
                {attempt && (
                  <div className={attempt.passed ? "status good" : "status bad"}>
                    {attempt.passed
                      ? "Tolerances met. Next stage unlocked."
                      : `Not yet. ${active.feedback}`}
                  </div>
                )}
                <canvas className="plot" ref={plotRef} width={640} height={180} />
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
