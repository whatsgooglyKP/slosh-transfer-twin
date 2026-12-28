import * as THREE from "three";

export type MissionSample = Record<string, number> | null;

type ShipRig = {
  group: THREE.Group;
  liquid: THREE.Mesh;
  surface: THREE.Mesh;
  bob: THREE.Mesh;
  arm: THREE.Mesh;
  plumes: THREE.Mesh[];
  tankHeight: number;
  tankRadius: number;
};

function steel(color: number, metalness = 0.86, roughness = 0.28) {
  return new THREE.MeshStandardMaterial({ color, metalness, roughness });
}

function makeShip(kind: "tanker" | "depot"): ShipRig {
  const group = new THREE.Group();
  const radius = kind === "tanker" ? 0.55 : 0.68;
  const height = kind === "tanker" ? 3.3 : 2.6;
  const hull = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius * 1.02, height, 48), steel(kind === "tanker" ? 0xd5dde4 : 0xb7c2cb));
  group.add(hull);

  for (const y of [-height * 0.28, 0, height * 0.28]) {
    const band = new THREE.Mesh(new THREE.TorusGeometry(radius * 1.01, 0.018, 8, 48), steel(0x8d99a3, 0.7, 0.4));
    band.rotation.x = Math.PI / 2;
    band.position.y = y;
    group.add(band);
  }

  const skirt = new THREE.Mesh(new THREE.CylinderGeometry(radius * 1.02, radius * 1.16, 0.55, 36), steel(0x6f7b84, 0.62, 0.38));
  skirt.position.y = -height / 2 - 0.18;
  group.add(skirt);

  const plumes: THREE.Mesh[] = [];
  const bells = kind === "tanker" ? 6 : 3;
  for (let i = 0; i < bells; i += 1) {
    const angle = (i / bells) * Math.PI * 2;
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.11, 0.22, 16), steel(0x4d565e, 0.9, 0.22));
    bell.position.set(Math.cos(angle) * radius * 0.42, -height / 2 - 0.48, Math.sin(angle) * radius * 0.42);
    group.add(bell);
    const plume = new THREE.Mesh(
      new THREE.ConeGeometry(0.08, 0.85, 12),
      new THREE.MeshBasicMaterial({ color: 0x9fd4ff, transparent: true, opacity: 0 }),
    );
    plume.position.copy(bell.position);
    plume.position.y -= 0.5;
    plume.rotation.x = Math.PI;
    group.add(plume);
    plumes.push(plume);
  }

  const nose = new THREE.Mesh(
    new THREE.ConeGeometry(radius, kind === "tanker" ? 1.05 : 0.62, 36),
    steel(0xe8eef3, 0.55, 0.34),
  );
  nose.position.y = height / 2 + (kind === "tanker" ? 0.48 : 0.28);
  group.add(nose);

  if (kind === "tanker") {
    for (const side of [-1, 1]) {
      const flap = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.7, 0.42), steel(0xc5d0d8, 0.7, 0.3));
      flap.position.set(side * (radius + 0.08), height * 0.22, 0);
      group.add(flap);
    }
  }

  const collar = new THREE.Mesh(
    new THREE.TorusGeometry(radius * 0.42, 0.045, 12, 36),
    new THREE.MeshStandardMaterial({ color: 0xf0c36a, metalness: 0.7, roughness: 0.25, emissive: 0x6a4a12, emissiveIntensity: 0.6 }),
  );
  collar.rotation.x = Math.PI / 2;
  collar.position.y = kind === "tanker" ? height / 2 + 0.02 : -height / 2 - 0.02;
  group.add(collar);
  for (let i = 0; i < 6; i += 1) {
    const petal = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.03, 0.16), steel(0xf2d48a, 0.65, 0.3));
    const angle = (i / 6) * Math.PI * 2;
    petal.position.set(Math.cos(angle) * radius * 0.42, collar.position.y, Math.sin(angle) * radius * 0.42);
    group.add(petal);
  }

  const tankHeight = height * 0.52;
  const tankRadius = radius * 0.72;
  const windowMat = new THREE.MeshStandardMaterial({
    color: 0x9fe7e2,
    metalness: 0.1,
    roughness: 0.15,
    transparent: true,
    opacity: 0.18,
    side: THREE.DoubleSide,
  });
  const tank = new THREE.Mesh(new THREE.CylinderGeometry(tankRadius, tankRadius, tankHeight, 32, 1, true), windowMat);
  group.add(tank);
  const windowPane = new THREE.Mesh(
    new THREE.PlaneGeometry(radius * 0.92, tankHeight * 0.92),
    new THREE.MeshStandardMaterial({
      color: 0x4ec4ea,
      emissive: 0x1a6f96,
      emissiveIntensity: 0.8,
      transparent: true,
      opacity: 0.72,
      side: THREE.DoubleSide,
    }),
  );
  windowPane.position.set(0, 0, radius * 1.02);
  group.add(windowPane);

  const liquid = new THREE.Mesh(
    new THREE.CylinderGeometry(tankRadius * 0.96, tankRadius * 0.96, 1, 32),
    new THREE.MeshStandardMaterial({ color: 0x2f9ec4, transparent: true, opacity: 0.72, roughness: 0.2, metalness: 0.05 }),
  );
  group.add(liquid);

  const surface = new THREE.Mesh(
    new THREE.CircleGeometry(tankRadius * 0.96, 32),
    new THREE.MeshStandardMaterial({ color: 0xc8f6ff, transparent: true, opacity: 0.85, side: THREE.DoubleSide }),
  );
  surface.rotation.x = -Math.PI / 2;
  group.add(surface);

  const bob = new THREE.Mesh(new THREE.SphereGeometry(0.07, 16, 16), steel(0xe0b15a, 0.35, 0.4));
  const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.42, 8), steel(0xe0b15a, 0.4, 0.35));
  group.add(bob, arm);

  return { group, liquid, surface, bob, arm, plumes, tankHeight, tankRadius };
}

function setLiquid(rig: ShipRig, fill: number, phi: number) {
  const clamped = Math.min(0.92, Math.max(0.08, fill));
  const liquidHeight = rig.tankHeight * clamped;
  rig.liquid.scale.y = liquidHeight;
  rig.liquid.position.set(0, -rig.tankHeight / 2 + liquidHeight / 2, rig.tankRadius * 0.15);
  rig.surface.position.set(0, -rig.tankHeight / 2 + liquidHeight, rig.tankRadius * 0.15);
  rig.surface.rotation.z = phi;
  rig.liquid.rotation.z = phi * 0.35;
  const length = 0.42;
  rig.bob.position.set(Math.sin(phi) * length, rig.surface.position.y - Math.cos(phi) * length, 0);
  rig.arm.position.set(Math.sin(phi) * length * 0.5, rig.surface.position.y - Math.cos(phi) * length * 0.5, 0);
  rig.arm.rotation.z = phi;
}

export function mountMission(mount: HTMLElement, getSample: () => MissionSample, getStage: () => string) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#04080d");
  const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 200);
  camera.position.set(7.2, 0.8, 11.6);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  mount.appendChild(renderer.domElement);

  const resize = () => {
    const width = mount.clientWidth;
    const height = mount.clientHeight;
    camera.aspect = width / Math.max(height, 1);
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
  };
  resize();

  scene.add(new THREE.HemisphereLight(0xc5ddff, 0x1a120c, 0.7));
  const sun = new THREE.DirectionalLight(0xfff4e0, 2.1);
  sun.position.set(6, 4, 8);
  scene.add(sun);
  const rim = new THREE.DirectionalLight(0x7eb6ff, 0.8);
  rim.position.set(-6, 1, -4);
  scene.add(rim);

  const tanker = makeShip("tanker");
  const depot = makeShip("depot");
  tanker.group.position.y = -1.85;
  depot.group.position.y = 1.95;
  scene.add(tanker.group, depot.group);

  const umbilical = new THREE.Mesh(
    new THREE.CylinderGeometry(0.035, 0.035, 0.7, 10),
    steel(0xd7b56a, 0.6, 0.3),
  );
  umbilical.position.y = 0.15;
  scene.add(umbilical);

  const earth = new THREE.Mesh(
    new THREE.SphereGeometry(18, 48, 32),
    new THREE.MeshStandardMaterial({ color: 0x1b4f78, roughness: 0.85 }),
  );
  earth.position.set(-8, -20, -16);
  scene.add(earth);
  const glow = new THREE.Mesh(
    new THREE.SphereGeometry(18.6, 48, 32),
    new THREE.MeshBasicMaterial({ color: 0x7ec8ff, transparent: true, opacity: 0.12, side: THREE.BackSide }),
  );
  glow.position.copy(earth.position);
  scene.add(glow);

  const starGeo = new THREE.BufferGeometry();
  const starPos = new Float32Array(1800);
  for (let i = 0; i < starPos.length; i += 1) starPos[i] = (Math.random() - 0.5) * 80;
  starGeo.setAttribute("position", new THREE.BufferAttribute(starPos, 3));
  scene.add(new THREE.Points(starGeo, new THREE.PointsMaterial({ color: 0xd5e4f2, size: 0.045 })));

  const vaporGeo = new THREE.BufferGeometry();
  const vaporPos = new Float32Array(180);
  for (let i = 0; i < vaporPos.length; i += 3) {
    vaporPos[i] = (Math.random() - 0.5) * 0.4;
    vaporPos[i + 1] = Math.random() * 1.2;
    vaporPos[i + 2] = (Math.random() - 0.5) * 0.4;
  }
  vaporGeo.setAttribute("position", new THREE.BufferAttribute(vaporPos, 3));
  const vapor = new THREE.Points(vaporGeo, new THREE.PointsMaterial({ color: 0xd7f4ff, size: 0.05, transparent: true, opacity: 0 }));
  vapor.position.set(0.7, 0.2, 0);
  scene.add(vapor);

  setLiquid(tanker, 0.62, 0);
  setLiquid(depot, 0.28, 0);

  let raf = 0;
  let frame = 0;
  const tick = () => {
    frame += 1;
    const sample = getSample();
    const stage = getStage();
    if (sample && "theta1" in sample) {
      tanker.group.rotation.z = sample.theta1 ?? 0;
      depot.group.rotation.z = sample.theta2 ?? 0;
      setLiquid(tanker, sample.fill1 ?? 0.62, sample.phi1_rad ?? 0);
      setLiquid(depot, sample.fill2 ?? 0.28, sample.phi2_rad ?? 0);
      const thrusting = Math.abs(sample.accel_mps2 ?? 0) > 0.002;
      for (const plume of [...tanker.plumes, ...depot.plumes]) {
        (plume.material as THREE.MeshBasicMaterial).opacity = thrusting ? 0.7 : 0;
      }
      if (stage.startsWith("15")) {
        const gap = Math.max(0, (sample.z2 ?? 0) - (sample.z1 ?? 0) - 4);
        depot.group.position.y = 1.95 + Math.min(1.4, gap * 0.4);
      } else {
        depot.group.position.y = 1.95;
      }
    } else {
      tanker.group.rotation.z = 0;
      depot.group.rotation.z = 0;
      setLiquid(tanker, 0.62, 0);
      setLiquid(depot, 0.28, 0);
      for (const plume of [...tanker.plumes, ...depot.plumes]) {
        (plume.material as THREE.MeshBasicMaterial).opacity = 0;
      }
      if (stage.startsWith("3") || stage.startsWith("4")) {
        depot.group.position.x = 0.35;
      } else {
        depot.group.position.x = 0;
      }
    }
    const venting = stage.startsWith("2") || stage.startsWith("9") || stage.startsWith("10") || stage.startsWith("12");
    (vapor.material as THREE.PointsMaterial).opacity = sample && venting ? 0.7 : 0;
    if (sample && venting) {
      vapor.position.y = 0.2 + ((frame % 40) / 40) * 0.4;
    }
    camera.lookAt(0, 0.2, 0);
    renderer.render(scene, camera);
    raf = requestAnimationFrame(tick);
  };
  tick();
  window.addEventListener("resize", resize);
  return () => {
    cancelAnimationFrame(raf);
    window.removeEventListener("resize", resize);
    renderer.dispose();
    if (renderer.domElement.parentElement === mount) mount.removeChild(renderer.domElement);
  };
}
