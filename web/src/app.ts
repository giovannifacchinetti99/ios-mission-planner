// The viewer: loads a replay (embedded in the page, from a URL, or from a
// file), builds the scene and the interface, and plays it back.

import * as THREE from 'three';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { bodyToSceneQuaternion, deputyInertial, LVLH_TO_SCENE_Q, lvlhArrayToScene, lvlhToScene } from './math/frames';
import { base64ToBytes, decodeReplay, type Channel, type Replay } from './replay/format';
import { cameraLabel } from './replay/camera';
import { quaternionAt, scalarAt, TimeIndex, vectorAt } from './replay/sampler';
import { Aids } from './scene/aids';
import { CampaignView, OUTCOME_COLORS } from './scene/campaign';
import { EarthSystem, type EarthTextureUrls } from './scene/earth';
import { buildChief, buildChiefGhost, buildDeputy, buildGhost, createMaterials, type ChiefModel, type DeputyModel, type Materials } from './scene/spacecraft';
import { clear, copyText, download, el, formatClock, formatDistance, formatNumber, formatSpeed, hideTooltip } from './ui/dom';
import { editorPage, galleryPage, infoPage, loadReference, Modal, statusBadge, type GalleryEntry } from './ui/panels';
import { PlotPanel, REFERENCE, SERIES, type PlotSpec } from './ui/plots';
import { detectServer, serverUrl, submitCampaignRun, follow } from './ui/server';
import { intervals, Timeline } from './ui/timeline';

type CameraMode = 'overview' | 'side' | 'chase' | 'port' | 'approach' | 'orbit';

const DEFAULT_TEXTURES: EarthTextureUrls = {
  earth_day: 'textures/earth_day_4096.jpg',
  earth_night: 'textures/earth_night_4096.jpg',
  earth_clouds_water: 'textures/earth_clouds_water_4096.jpg',
};

interface Label { element: HTMLDivElement; position: THREE.Vector3; kind: string }

export class App {
  private readonly root: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly composer: EffectComposer;
  private readonly bloom: UnrealBloomPass;
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(45, 1, 0.02, 5e10);
  private readonly earth: EarthSystem;
  private readonly sunLight = new THREE.DirectionalLight(0xfff3e2, 3.2);
  private readonly earthshine = new THREE.HemisphereLight(0x000000, 0x7d9fdc, 0.6);
  private readonly ambient = new THREE.AmbientLight(0x8a9ab8, 0.035);
  private readonly materials: Materials;
  private readonly pmrem: THREE.PMREMGenerator;
  private environmentLevel = -1;

  // replay
  private replay: Replay | null = null;
  private bytes: Uint8Array | null = null;
  private fileName = '';
  private index: TimeIndex | null = null;
  private ch: Record<string, Channel | undefined> = {};
  private content = new THREE.Group();
  private chief: ChiefModel | null = null;
  private deputy: DeputyModel | null = null;
  private ghost: THREE.Group | null = null;
  private plumeArrow: THREE.ArrowHelper | null = null;
  private chiefGhost: THREE.Group | null = null;
  private aids: Aids | null = null;
  private campaign: CampaignView | null = null;
  private trajectoryExtent = 100;
  private trajectoryCenter = new THREE.Vector3();
  private reference: Record<string, unknown> | null = null;

  // playback
  private time = 0;
  private t0 = 0;
  private t1 = 1;
  private playing = true;
  private speed = 60;
  private lastFrame = performance.now();
  private lastOrbitUpdate = -1e9;

  // camera
  private mode: CameraMode = 'overview';
  private azimuth = -0.6;
  private elevation = 0.3;
  private zoom = 1;
  private readonly focus = new THREE.Vector3();
  private readonly deputyPosition = new THREE.Vector3();
  private readonly deputyQuaternion = new THREE.Quaternion();
  private readonly sunScene = new THREE.Vector3(1, 0, 0);
  private range = 10;

  // layers
  private layers: Record<string, boolean> = {
    trajectory: true, corridor: true, estimate: true, ghost: true, sensor: true, labels: true, plumes: true,
    clouds: true, atmosphere: true, orbits: true, bloom: true, shadows: true, plots: true,
  };

  // interface
  private readonly ui: Record<string, HTMLElement> = {};
  private timeline: Timeline | null = null;
  private plots: PlotPanel;
  private labels: Label[] = [];
  private readonly modal = new Modal();
  private gallery: GalleryEntry[] | null = null;
  private galleryError: string | null = null;
  private readonly raycaster = new THREE.Raycaster();

  constructor(root: HTMLElement) {
    this.root = root;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true, preserveDrawingBuffer: true,
      powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.0;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    const sceneElement = el('div', { class: 'scene' });
    sceneElement.append(this.renderer.domElement);
    root.append(sceneElement);

    this.composer = new EffectComposer(this.renderer);
    this.composer.addPass(new RenderPass(this.scene, this.camera));
    // only what is brighter than white glows: the Sun, the plumes, the glint
    this.bloom = new UnrealBloomPass(new THREE.Vector2(256, 256), 0.7, 0.5, 1.15);
    this.composer.addPass(this.bloom);
    this.composer.addPass(new OutputPass());

    this.pmrem = new THREE.PMREMGenerator(this.renderer);
    this.materials = createMaterials();
    this.earth = new EarthSystem(6378137);
    this.scene.add(this.earth.inertial, this.earth.sun, this.sunLight, this.sunLight.target, this.earthshine, this.ambient,
      this.content);

    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(2048, 2048);
    this.sunLight.shadow.bias = -0.0004;
    this.sunLight.shadow.normalBias = 0.02;

    this.plots = new PlotPanel((time) => this.seek(time));
    this.buildInterface();
    this.bindPointer();
    window.addEventListener('resize', () => this.resize());
    this.resize();
  }

  // ------------------------------------------------------------------ interface

  private buildInterface(): void {
    const ui = this.ui;
    ui.title = el('div', { class: 'title', text: 'Mission replay' });
    ui.subtitle = el('div', { class: 'subtitle' });
    const button = (text: string, handler: () => void, title = '') => {
      const b = el('button', { class: 'btn', type: 'button', text, title });
      b.addEventListener('click', handler);
      return b;
    };
    ui.galleryButton = button('Gallery', () => this.openGallery(), 'All the missions of this site');
    ui.infoButton = button('About this run', () => this.openInfo(), 'Provenance, and how to reproduce it');
    ui.editorButton = button('New mission', () => this.openEditor(), 'Change the scenario and run it');
    ui.shareButton = button('Link', () => this.share(), 'Copy a link to this moment');
    root(this.root, el('div', { class: 'panel topbar' },
      el('div', { class: 'titles' }, ui.title, ui.subtitle),
      el('div', { class: 'actions' }, ui.galleryButton, ui.editorButton, ui.infoButton, ui.shareButton)));

    ui.hud = el('div', { class: 'panel hud' });
    ui.side = el('div', { class: 'panel side' });
    ui.side.style.display = 'none';
    root(this.root, ui.hud, ui.side, this.plots.element);

    ui.play = button('Pause', () => this.setPlaying(!this.playing));
    const speed = el('select', { class: 'btn', title: 'Playback speed' });
    for (const s of [1, 10, 30, 60, 200, 600, 2000]) speed.append(el('option', { value: String(s), text: `${s}x` }));
    speed.value = String(this.speed);
    speed.addEventListener('change', () => { this.speed = Number(speed.value); });
    ui.speed = speed;
    ui.clock = el('span', { class: 'clock' });
    const cams = el('span', { class: 'btn-group cams' });
    const cameraButtons: [CameraMode, string, string][] = [
      ['overview', 'Overview', 'Both spacecraft; drag to turn, wheel to zoom out to the whole Earth'],
      ['side', 'Side', 'Along the orbit normal, as the trajectory plots'],
      ['chase', 'Chase', 'Behind the servicer'],
      ['port', 'Sensor', 'What the relative-navigation sensor sees'],
      ['approach', 'Approach', 'The whole approach, kilometres wide'],
      ['orbit', 'Orbit', 'The orbits around the Earth'],
    ];
    for (const [mode, text, title] of cameraButtons) {
      const b = button(text, () => this.setCamera(mode), title);
      b.dataset.cam = mode;
      cams.append(b);
    }
    ui.cams = cams;
    ui.layersButton = button('Layers', () => ui.menu.classList.toggle('open'));
    ui.timelineHost = el('div', { style: 'flex: 1 1 300px; min-width: 160px; display: flex' });
    root(this.root, el('div', { class: 'panel controls' }, ui.play, speed, ui.timelineHost, ui.clock, cams, ui.layersButton));

    ui.menu = el('div', { class: 'panel menu' });
    const groups: [string, [string, string][]][] = [
      ['Guidance and navigation', [['trajectory', 'Trajectory'], ['corridor', 'Approach corridor'], ['estimate', 'Navigation estimate, 3σ'],
        ['ghost', 'Commanded attitude'], ['sensor', 'Sensor field of view and line of sight'], ['plumes', 'Thruster plumes']]],
      ['Scene', [['labels', 'Labels'], ['orbits', 'Orbits and ground track'], ['clouds', 'Clouds'], ['atmosphere', 'Atmosphere'],
        ['shadows', 'Shadows'], ['bloom', 'Glow'], ['plots', 'Plots']]],
    ];
    for (const [title, items] of groups) {
      ui.menu.append(el('h3', { text: title }));
      for (const [key, text] of items) {
        const box = el('input', { type: 'checkbox' });
        box.checked = this.layers[key];
        box.addEventListener('change', () => { this.layers[key] = box.checked; this.applyLayers(); });
        ui.menu.append(el('label', {}, box, text));
      }
    }
    root(this.root, ui.menu);

    ui.labels = el('div', { class: 'labels' });
    ui.reticle = el('div', { class: 'reticle' });
    ui.keypoints = el('canvas', { class: 'keypoints' });
    ui.readout = el('div', { class: 'camera-readout' });
    ui.saveFrame = el('button', { class: 'btn camera-save', type: 'button', text: 'Save frame and label',
      title: 'The image of the camera, 1024 x 1024, and the true pose of the target with its keypoints (JSON)' });
    ui.saveFrame.addEventListener('click', () => this.saveCameraFrame());
    ui.message = el('div', { class: 'message' });
    ui.loading = el('div', { class: 'loading', text: 'Loading...' });
    ui.credits = el('div', { class: 'credits', text: 'Earth: NASA Blue Marble, Black Marble, VIIRS/MODIS via GIBS' });
    ui.toast = el('div', { class: 'panel toast' });
    root(this.root, ui.labels, ui.keypoints, ui.reticle, ui.readout, ui.saveFrame, ui.credits, ui.toast, this.modal.element, ui.message, ui.loading);

    window.addEventListener('keydown', (event) => {
      if (this.modal.isOpen || (event.target as HTMLElement).closest('input, textarea, select')) return;
      if (event.code === 'Space') { event.preventDefault(); this.setPlaying(!this.playing); }
      if (event.key === 'ArrowRight') this.seek(this.time + (this.t1 - this.t0) / 200);
      if (event.key === 'ArrowLeft') this.seek(this.time - (this.t1 - this.t0) / 200);
      const keys: Record<string, CameraMode> = { '1': 'overview', '2': 'side', '3': 'chase', '4': 'port', '5': 'approach', '6': 'orbit' };
      if (keys[event.key]) this.setCamera(keys[event.key]);
    });
  }

  private toast(text: string): void {
    const toast = this.ui.toast;
    toast.textContent = text;
    toast.classList.add('open');
    setTimeout(() => toast.classList.remove('open'), 2200);
  }

  private fail(text: string): void {
    this.ui.message.textContent = text;
    this.ui.message.classList.add('open');
    this.ui.loading.style.display = 'none';
  }

  private applyLayers(): void {
    const l = this.layers;
    const sensorView = this.mode === 'port';
    if (this.aids) {
      this.aids.trajectory.visible = l.trajectory && !sensorView;
      this.aids.path.visible = l.trajectory && !sensorView;
      this.aids.corridor.visible = l.corridor && !sensorView;
      this.aids.holdPoints.visible = l.trajectory && !sensorView;
      this.aids.estimate.visible = l.estimate && !sensorView;
    }
    if (this.ghost) this.ghost.visible = l.ghost;
    this.earth.setCloudsVisible(l.clouds);
    this.earth.setAtmosphereVisible(l.atmosphere);
    this.earth.orbits.visible = l.orbits;
    this.earth.groundTrack.visible = l.orbits;
    this.bloom.enabled = l.bloom;
    this.renderer.shadowMap.enabled = l.shadows;
    this.sunLight.castShadow = l.shadows;
    this.plots.element.classList.toggle('hidden', !l.plots);
    this.ui.labels.style.display = l.labels ? '' : 'none';
  }

  private setPlaying(value: boolean): void {
    if (value && this.time >= this.t1 - 1e-6) this.time = this.t0;
    this.playing = value;
    this.ui.play.textContent = value ? 'Pause' : 'Play';
  }

  private setCamera(mode: CameraMode): void {
    this.mode = mode;
    if (mode === 'approach' || mode === 'orbit' || mode === 'overview') this.zoom = 1;
    if (mode === 'approach') { this.azimuth = 0; this.elevation = 0.12; }
    if (mode === 'orbit') { this.azimuth = -0.4; this.elevation = 0.45; }
    for (const b of this.ui.cams.querySelectorAll<HTMLButtonElement>('button')) b.classList.toggle('active', b.dataset.cam === mode);
    this.ui.reticle.style.display = mode === 'port' ? 'block' : 'none';
    this.ui.readout.style.display = mode === 'port' ? 'block' : 'none';
    this.ui.saveFrame.style.display = mode === 'port' && this.replay?.header.geometry?.pose_camera ? 'block' : 'none';
    this.applyLayers();
  }

  private seek(time: number): void {
    this.time = Math.min(Math.max(time, this.t0), this.t1);
    this.lastOrbitUpdate = -1e9;
  }

  private async share(): Promise<void> {
    const url = new URL(location.href);
    url.searchParams.set('t', this.time.toFixed(0));
    url.searchParams.set('cam', this.mode);
    url.searchParams.set('play', '0');
    if (!this.bytes || url.searchParams.get('run')) {
      this.toast((await copyText(url.toString())) ? 'Link copied' : url.toString());
    } else {
      this.toast((await copyText(url.toString())) ? 'Link copied (it points to this page)' : url.toString());
    }
  }

  // ------------------------------------------------------------------ pointer

  private bindPointer(): void {
    const canvas = this.renderer.domElement;
    const pointers = new Map<number, [number, number]>();
    let last: [number, number] | null = null, pinch = 0, moved = 0;
    canvas.addEventListener('pointerdown', (event) => {
      pointers.set(event.pointerId, [event.clientX, event.clientY]);
      last = [event.clientX, event.clientY];
      moved = 0;
      canvas.setPointerCapture(event.pointerId);
      this.ui.menu.classList.remove('open');
    });
    canvas.addEventListener('pointermove', (event) => {
      if (!pointers.has(event.pointerId)) return;
      pointers.set(event.pointerId, [event.clientX, event.clientY]);
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        const distance = Math.hypot(a[0] - b[0], a[1] - b[1]);
        if (pinch > 0) this.zoomBy(pinch / distance);
        pinch = distance;
      } else if (last) {
        const dx = event.clientX - last[0], dy = event.clientY - last[1];
        moved += Math.abs(dx) + Math.abs(dy);
        this.azimuth -= dx * 0.006;
        this.elevation = Math.min(Math.max(this.elevation + dy * 0.006, -1.5), 1.5);
        last = [event.clientX, event.clientY];
        if (this.mode === 'side' || this.mode === 'chase' || this.mode === 'port') this.setCamera('overview');
      }
    });
    const release = (event: PointerEvent) => {
      pointers.delete(event.pointerId);
      if (moved < 4 && this.campaign && event.type === 'pointerup') this.pickRun(event);
      last = null; pinch = 0;
    };
    canvas.addEventListener('pointerup', release);
    canvas.addEventListener('pointercancel', release);
    canvas.addEventListener('wheel', (event) => {
      event.preventDefault();
      this.zoomBy(Math.exp(event.deltaY * 0.0012));
    }, { passive: false });
  }

  private zoomBy(factor: number): void {
    this.zoom = Math.min(Math.max(this.zoom * factor, 0.05), 2e6);
    if (this.mode === 'side' && factor !== 1) this.setCamera('overview');
  }

  private pickRun(event: PointerEvent): void {
    if (!this.campaign) return;
    const box = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(((event.clientX - box.left) / box.width) * 2 - 1, -((event.clientY - box.top) / box.height) * 2 + 1);
    this.raycaster.setFromCamera(pointer, this.camera);
    this.raycaster.params.Line = { threshold: Math.max(0.05, this.camera.position.distanceTo(this.focus) * 0.01) };
    const index = this.campaign.pick(this.raycaster);
    if (index >= 0) this.selectRun(index);
  }

  // ------------------------------------------------------------------ loading

  async start(): Promise<void> {
    const params = new URLSearchParams(location.search);
    const textureElement = document.getElementById('ios-replay-textures');
    let textures = DEFAULT_TEXTURES;
    const textureText = textureElement?.textContent?.trim() ?? '';
    if (textureText && !textureText.startsWith('@@')) {
      try { textures = JSON.parse(textureText); } catch { /* keep the defaults */ }
    }
    const texturesReady = this.earth.loadTextures(textures, this.renderer);
    void detectServer();
    for (const item of (params.get('layers') ?? '').split(',').filter(Boolean)) {
      const on = !item.startsWith('-');
      const key = item.replace(/^[-+]/, '');
      if (key in this.layers) this.layers[key] = on;
    }
    this.applyLayers();
    this.setCamera((params.get('cam') as CameraMode) ?? 'overview');
    requestAnimationFrame((now) => this.frame(now));

    const embedded = document.getElementById('ios-replay-data')?.textContent?.trim() ?? '';
    try {
      if (embedded && !embedded.startsWith('@@')) {
        await this.open(base64ToBytes(embedded), 'replay.iosr');
        this.ui.galleryButton.style.display = 'none';
      } else if (params.get('run')) {
        await this.openUrl(params.get('run')!);
      } else {
        this.ui.loading.style.display = 'none';
        await this.loadGallery();
        if (this.gallery?.length) {
          // a mission plays behind the gallery
          await this.openUrl(this.gallery[0].file, false);
        }
        this.openGallery();
      }
    } catch (error) {
      this.fail(`The replay could not be opened.\n${(error as Error).message}`);
    }
    await texturesReady;
    const t = params.get('t');
    if (t) this.seek(Number(t));
    if (params.get('play') === '0') this.setPlaying(false);
    if (params.get('speed')) { this.speed = Number(params.get('speed')); (this.ui.speed as HTMLSelectElement).value = String(this.speed); }
  }

  private async loadGallery(): Promise<void> {
    if (this.gallery) return;
    try {
      const response = await fetch('gallery.json', { cache: 'no-cache' });
      if (!response.ok) throw new Error(`${response.status}`);
      this.gallery = (await response.json()).entries as GalleryEntry[];
    } catch {
      this.gallery = null;
      this.galleryError = 'No gallery here. Open a replay file, or a page written by export_viewer.';
    }
  }

  async openUrl(url: string, updateAddress = true): Promise<void> {
    this.ui.loading.style.display = 'block';
    this.ui.loading.textContent = 'Loading the replay...';
    const response = await fetch(url);
    if (!response.ok) throw new Error(`${url}: ${response.status} ${response.statusText}`);
    const bytes = new Uint8Array(await response.arrayBuffer());
    await this.open(bytes, url.split('/').pop()?.split('?')[0] || 'replay.iosr');
    if (updateAddress && !url.startsWith('blob:')) {
      const address = new URL(location.href);
      address.searchParams.set('run', url);
      address.searchParams.delete('t');
      history.replaceState(null, '', address);
    }
  }

  async open(bytes: Uint8Array, name: string): Promise<void> {
    const replay = await decodeReplay(bytes);
    this.bytes = bytes;
    this.fileName = name;
    this.load(replay);
    this.ui.loading.style.display = 'none';
    this.ui.message.classList.remove('open');
    this.modal.close();
  }

  private disposeContent(): void {
    this.scene.remove(this.content);
    this.content.traverse((object) => {
      const mesh = object as THREE.Mesh;
      mesh.geometry?.dispose?.();
    });
    this.content = new THREE.Group();
    this.scene.add(this.content);
    clear(this.ui.labels);
    this.labels = [];
    this.chief = this.deputy = null;
    this.ghost = null;
    this.plumeArrow = null;
    this.chiefGhost = null;
    this.aids = null;
    this.campaign = null;
  }

  private load(replay: Replay): void {
    this.disposeContent();
    this.replay = replay;
    const header = replay.header;
    document.title = header.title;
    this.ui.title.textContent = header.title;
    const epoch = header.frame?.epoch ? `${header.frame.epoch.replace('T', ' ').slice(0, 16)} UTC` : '';
    this.ui.subtitle.textContent = [epoch, header.frame ? `${header.frame.altitude_km.toFixed(0)} km, ${header.frame.inclination_deg.toFixed(1)}°` : '',
      'LVLH frame of the target', header.kind === 'campaign' ? `${header.runs?.length ?? 0} runs` : ''].filter(Boolean).join(' · ');

    const materials = this.materials;
    if (header.geometry) {
      this.chief = buildChief(header.geometry.chief, materials);
      this.content.add(this.chief.group);
      this.deputy = buildDeputy(header.geometry.deputy, materials);
      this.content.add(this.deputy.group);
      this.ghost = buildGhost(header.geometry.deputy);
      this.content.add(this.ghost);
    }
    this.addLabel('target', new THREE.Vector3(), 'chief');
    this.addLabel('servicer', this.deputyPosition, 'deputy');
    (header.hold_points ?? []).forEach((p, k) => this.addLabel(`S${k + 1}`, lvlhToScene(p[0], p[1], p[2]), 'hold'));

    if (header.kind === 'campaign') this.loadCampaign(replay);
    else this.loadRun(replay);
    this.applyLayers();
    this.resize();
    this.seek(this.t0);
    this.setPlaying(true);
  }

  private loadRun(replay: Replay): void {
    const header = replay.header;
    const names = ['t', 'phase', 'rel_pos', 'att', 'att_cmd', 'est_pos', 'est_cov', 'est_std', 'thrust', 'sun', 'illum', 'eclipse',
      'chief_eci', 'port_axial', 'port_lateral', 'port_closing', 'att_err', 'att_knowledge_err', 'dv', 'wheel_h', 'meas_valid',
      'rel_vel', 'chief_att', 'capture_stroke', 'capture_force', 'plume_force', 'plume_pressure',
      'chief_att_est', 'pose_pixels'];
    this.ch = {};
    for (const name of names) this.ch[name] = replay.channels.get(name);
    const t = this.ch.t!.data as Float64Array;
    this.index = new TimeIndex(t);
    this.t0 = this.index.start;
    this.t1 = this.index.end;

    if (this.ch.chief_att_est && header.geometry) {
      this.chiefGhost = buildChiefGhost(header.geometry.chief);
      this.chiefGhost.visible = false;
      this.content.add(this.chiefGhost);
    }
    if (this.ch.plume_force) {
      this.plumeArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, 0xff9b4a, 0.25, 0.14);
      this.plumeArrow.visible = false;
      this.content.add(this.plumeArrow);
    }
    this.aids = new Aids(header, t, this.ch.rel_pos!, this.ch.phase);
    this.content.add(this.aids.group);
    if (this.deputy) this.deputy.group.add(this.aids.fov);

    // extent of the trajectory, for the approach camera
    const box = new THREE.Box3();
    const p = new THREE.Vector3();
    for (let k = 0; k < t.length; k += Math.max(1, Math.floor(t.length / 500))) box.expandByPoint(lvlhArrayToScene(this.ch.rel_pos!.data, 3 * k, p));
    box.expandByPoint(new THREE.Vector3());
    box.getCenter(this.trajectoryCenter);
    this.trajectoryExtent = Math.max(box.getSize(p).length(), 50);
    this.aids.buildGrid(Math.max(Math.abs(box.min.x), Math.abs(box.max.x), 100));
    for (const tick of this.aids.gridTicks) this.addLabel(tick.text, tick.position, 'grid');

    const meas = this.ch.meas_valid, illum = this.ch.illum, eclipse = this.ch.eclipse;
    const axial = this.ch.port_axial;
    const maxRange = Number(header.geometry?.deputy?.sensor_max_range ?? 1e4);
    this.timeline = new Timeline({
      start: this.t0, end: this.t1, phases: header.phases ?? [], events: header.events ?? [],
      dropouts: meas ? intervals(t, (k) => meas.data[k] === 0 && (!axial || axial.data[k] < maxRange)) : [],
      eclipses: illum ? intervals(t, (k) => illum.data[k] < 0.5) : eclipse ? intervals(t, (k) => eclipse.data[k] === 1) : [],
    }, (time) => this.seek(time));
    this.ui.timelineHost.replaceChildren(this.timeline.element);
    this.timeline.element.style.flex = '1';

    this.plots.setPlots(this.runPlots(replay), ['range', 'closing', 'navigation']);
    this.renderResult();
  }

  private loadCampaign(replay: Replay): void {
    this.campaign = new CampaignView(replay);
    this.content.add(this.campaign.group);
    this.t0 = 0;
    this.t1 = this.campaign.duration;
    this.index = null;
    this.trajectoryExtent = 7000;
    this.trajectoryCenter.set(-2500, 0, 0);
    const header = replay.header;
    this.timeline = new Timeline({ start: 0, end: this.t1, phases: [], events: [], dropouts: [], eclipses: [] },
      (time) => this.seek(time));
    this.ui.timelineHost.replaceChildren(this.timeline.element);
    this.timeline.element.style.flex = '1';
    const first = this.campaign.runs.findIndex((r) => r.outcome !== 'docked');
    this.selectRun(first >= 0 ? first : 0);
    this.plots.setPlots(this.campaignPlots(replay), ['contact', 'deltav']);
    void header;
  }

  private selectRun(index: number): void {
    if (!this.campaign || !this.replay) return;
    this.campaign.select(index);
    const run = this.campaign.runs[index];
    const phases = this.replay.header.phases ?? [];
    // phases of the selected run on the timeline
    const runPhases: { id: number; label: string; color: string; start: number; end: number }[] = [];
    for (let k = run.start; k < run.end; k++) {
      const id = this.campaign.phase[k];
      const last = runPhases[runPhases.length - 1];
      if (!last || last.id !== id) {
        const info = phases.find((p) => p.id === id);
        if (last) last.end = this.campaign.t[k];
        runPhases.push({ id, label: info?.label ?? String(id), color: info?.color ?? '#8d99ab', start: this.campaign.t[k], end: this.campaign.t[k] });
      }
    }
    if (runPhases.length) runPhases[runPhases.length - 1].end = this.campaign.t[run.end - 1];
    this.timeline?.setData({ start: 0, end: this.t1, phases: runPhases, events: [], dropouts: [], eclipses: [] });
    this.renderCampaignSide();
  }

  // ------------------------------------------------------------------ plots and panels

  private runPlots(replay: Replay): PlotSpec[] {
    const header = replay.header;
    const ch = this.ch;
    const t = ch.t!.data;
    const n = t.length;
    const specs: PlotSpec[] = [];
    const eclipses = this.timeline ? (this.timeline as any).data.eclipses as [number, number][] : [];
    const column = (c: Channel | undefined, j: number, scale = 1) => {
      const out = new Float32Array(n);
      if (c) for (let k = 0; k < n; k++) out[k] = c.data[k * c.width + j] * scale;
      return out;
    };
    if (ch.port_axial) {
      // after first contact the distance is the stroke of the capture: shown in its own plot
      const axial = column(ch.port_axial, 0);
      if (ch.capture_stroke) {
        const capturing = new Set((header.phases ?? []).filter((p) => p.id === 10 || p.id === 11).map((p) => p.id));
        for (let k = 0; k < n; k++) if (ch.phase && capturing.has(ch.phase.data[k])) axial[k] = NaN;
      }
      specs.push({ id: 'range', title: 'Distance between the ports', unit: 'm', t, logY: true,
        series: [{ label: 'distance', color: SERIES[0], y: axial }], bands: eclipses,
        format: (v) => formatNumber(v) });
      if (ch.port_closing) {
        const limit = header.closing_speed_limit;
        const factor = Number((header.scenario as any)?.guidance?.abort_closing_speed_factor ?? 1.5);
        const allowed = new Float32Array(n), abort = new Float32Array(n);
        for (let k = 0; k < n; k++) {
          const d = Math.max(axial[k], 0);
          allowed[k] = limit ? limit.floor + limit.slope * d : NaN;
          abort[k] = limit ? factor * (limit.floor + limit.slope * d) : NaN;
        }
        const limits = header.docking_limits;
        const closing = column(ch.port_closing, 0);
        let fastest = 0;
        for (let k = 0; k < n; k++) if (Number.isFinite(closing[k])) fastest = Math.max(fastest, closing[k]);
        specs.push({ id: 'closing', title: 'Closing speed against distance', unit: 'm/s', t, x: axial, xLabel: 'distance', xUnit: 'm', logX: true,
          yMax: Math.max(1.4 * fastest, limits ? 1.3 * limits.axial_speed_max : 0.1),
          series: [
            { label: 'closing speed', color: SERIES[0], y: closing },
            { label: 'abort threshold', color: REFERENCE, y: abort, dashed: true },
          ],
          box: limits ? { x0: 1e-3, x1: 0.05, y0: limits.axial_speed_min, y1: limits.axial_speed_max, label: 'contact limits' } : undefined,
          format: (v) => formatNumber(v) });
      }
    }
    if (ch.est_pos && ch.rel_pos) {
      const error = new Float32Array(n), bound = new Float32Array(n);
      for (let k = 0; k < n; k++) {
        let s = 0;
        for (let j = 0; j < 3; j++) { const d = ch.est_pos.data[3 * k + j] - ch.rel_pos.data[3 * k + j]; s += d * d; }
        error[k] = Math.sqrt(s);
        if (ch.est_cov) {
          const c = ch.est_cov.data;
          bound[k] = 3 * Math.sqrt(Math.max(c[6 * k] + c[6 * k + 3] + c[6 * k + 5], 0));
        } else if (ch.est_std) {
          const c = ch.est_std.data, w = ch.est_std.width;
          bound[k] = 3 * Math.hypot(c[w * k], c[w * k + 1], c[w * k + 2]);
        }
      }
      specs.push({ id: 'navigation', title: 'Navigation error', unit: 'm', t, logY: true, bands: eclipses,
        series: [{ label: 'position error', color: SERIES[0], y: error }, { label: '3σ bound', color: REFERENCE, y: bound, dashed: true }] });
    }
    if (ch.dv) specs.push({ id: 'deltav', title: 'Velocity change', unit: 'm/s', t, series: [{ label: 'Δv', color: SERIES[0], y: column(ch.dv, 0) }] });
    if (ch.att_err) {
      const deg = 180 / Math.PI;
      const series = [{ label: 'pointing error', color: SERIES[0], y: column(ch.att_err, 0, deg) }];
      if (ch.att_knowledge_err) series.push({ label: 'knowledge error', color: SERIES[1], y: column(ch.att_knowledge_err, 0, deg) });
      specs.push({ id: 'attitude', title: 'Attitude error', unit: 'deg', t, logY: true, series, bands: eclipses });
    }
    if (ch.wheel_h) {
      const limit = Number((header.scenario as any)?.deputy?.wheels?.max_momentum ?? 1);
      specs.push({ id: 'wheels', title: 'Wheel momentum', unit: '% of capacity', t, yMin: -100, yMax: 100,
        series: ['x', 'y', 'z'].map((axis, j) => ({ label: axis, color: SERIES[j], y: column(ch.wheel_h, j, 100 / limit) })) });
    }
    if (ch.plume_force) {
      const magnitude = new Float32Array(n);
      for (let k = 0; k < n; k++) {
        magnitude[k] = 1000 * Math.hypot(ch.plume_force.data[3 * k], ch.plume_force.data[3 * k + 1], ch.plume_force.data[3 * k + 2]);
      }
      specs.push({ id: 'plume', title: 'Plume force on the target', unit: 'mN', t,
        series: [{ label: 'plume force', color: SERIES[1], y: magnitude }] });
    }
    if (ch.capture_force && ch.capture_stroke) {
      // only the minute after contact
      const start = (header.phases ?? []).find((p) => p.id === 10)?.start ?? 0;
      const first = t.findIndex((v) => v >= start - 2);
      const slice = <T extends ArrayLike<number>>(values: T) => Array.prototype.slice.call(values, Math.max(first, 0)) as number[];
      specs.push({ id: 'capture', title: 'Capture: force at the interface', unit: 'N', t: slice(t),
        series: [{ label: 'force', color: SERIES[0], y: slice(column(ch.capture_force, 0)) }] });
      specs.push({ id: 'stroke', title: 'Capture: stroke of the platform', unit: 'cm', t: slice(t),
        series: [{ label: 'stroke', color: SERIES[0], y: slice(column(ch.capture_stroke, 0, 100)) }] });
    }
    for (const extra of header.series ?? []) {
      const c = replay.channels.get(extra.channel);
      if (!c) continue;
      specs.push({ id: `custom-${extra.channel}`, title: extra.label, unit: extra.unit ?? c.unit, t,
        series: [{ label: extra.label, color: SERIES[0], y: column(c, extra.column ?? 0) }] });
    }
    return specs;
  }

  private campaignPlots(replay: Replay): PlotSpec[] {
    const header = replay.header;
    const contact = replay.channels.get('contact');
    const runs = header.runs ?? [];
    const n = runs.length;
    const seeds = new Float32Array(runs.map((r) => r.seed));
    const specs: PlotSpec[] = [];
    if (contact) {
      const names = header.contact_quantities ?? [];
      const lateral = new Float32Array(n), axial = new Float32Array(n);
      const li = names.indexOf('lateral misalignment [m]'), ai = names.indexOf('axial speed [m/s]');
      for (let k = 0; k < n; k++) {
        lateral[k] = contact.data[k * contact.width + li];
        axial[k] = contact.data[k * contact.width + ai];
      }
      const limits = header.limits ?? {};
      const lateralLimit = Number(limits['lateral misalignment [m]'] ?? 0.1);
      const axialLimit = (limits['axial speed [m/s]'] ?? [0.05, 0.1]) as [number, number];
      // one series per outcome, so that the colour and the legend name it
      const outcomes = [...new Set(runs.map((r) => r.outcome))].filter((o) => o !== 'aborted' && o !== 'timeout');
      specs.push({
        id: 'contact', title: 'Conditions at contact', unit: 'm/s', t: seeds, x: lateral, xLabel: 'lateral misalignment', xUnit: 'm',
        series: outcomes.map((outcome) => ({
          label: outcome, color: OUTCOME_COLORS[outcome] ?? REFERENCE, points: true,
          y: axial.map((v, k) => (runs[k].outcome === outcome ? v : NaN)),
        })),
        box: { x0: 0, x1: lateralLimit, y0: axialLimit[0], y1: axialLimit[1], label: 'limits' },
        format: (v) => formatNumber(v),
        pointLabel: (k) => `seed ${runs[k].seed} · lateral ${formatNumber(lateral[k])} m`,
        onPick: (k) => this.selectRun(k),
        cursorIndex: () => Math.max(this.campaign?.selection ?? 0, 0),
      });
    }
    const dv = replay.channels.get('delta_v');
    if (dv) {
      specs.push({ id: 'deltav', title: 'Velocity change of each run', unit: 'm/s', t: seeds, x: seeds, xLabel: 'seed',
        series: [{ label: 'Δv', color: SERIES[0], y: dv.data as Float32Array, points: true }],
        pointLabel: (k) => `seed ${runs[k].seed} · ${runs[k].outcome}`, onPick: (k) => this.selectRun(k),
        cursorIndex: () => Math.max(this.campaign?.selection ?? 0, 0) });
    }
    return specs;
  }

  private renderResult(): void {
    const side = this.ui.side;
    clear(side);
    const summary = this.replay?.header.summary;
    if (!summary) return;
    side.append(el('h2', {}, 'Outcome ', statusBadge(String(summary.outcome))));
    if (summary.abort_reason) side.append(el('div', { class: 'muted small', text: `Reason: ${summary.abort_reason}` }));
    const table = el('table');
    for (const row of summary.contact ?? []) {
      const limit = Array.isArray(row.limit) ? `${row.limit[0]} to ${row.limit[1]}` : `max ${row.limit}`;
      table.append(el('tr', {}, el('td', { text: row.name }), el('td', { class: 'num', text: formatNumber(row.value) }),
        el('td', { class: 'muted', text: limit }), el('td', {}, el('span', { class: `status ${row.ok ? 'good' : 'critical'}`, text: row.ok ? 'ok' : 'out' }))));
    }
    if ((summary.contact ?? []).length) side.append(el('div', { class: 'small muted', text: 'Conditions at first contact' }), table);
    const capture = summary.capture as Record<string, any> | undefined;
    if (capture) {
      side.append(el('h2', {}, 'Capture ', statusBadge(capture.captured ? 'docked' : 'collision')));
      const ct = el('table');
      for (const [key, value] of Object.entries(capture)) {
        if (typeof value === 'number') ct.append(el('tr', {}, el('td', { text: key.replace(/_/g, ' ') }), el('td', { class: 'num', text: formatNumber(value) })));
      }
      side.append(ct);
    }
    const dv = el('table');
    for (const [phase, value] of Object.entries(summary.delta_v_by_phase ?? {})) {
      dv.append(el('tr', {}, el('td', { text: phase }), el('td', { class: 'num', text: `${(value as number).toFixed(3)} m/s` })));
    }
    side.append(el('div', { class: 'small muted', text: 'Velocity change by phase', style: 'margin-top:8px' }), dv);
  }

  private renderCampaignSide(): void {
    const side = this.ui.side;
    clear(side);
    side.style.display = 'block';
    const header = this.replay!.header;
    const s = header.summary ?? {};
    const [lo, hi] = s.success_interval_95 ?? [0, 1];
    side.append(el('h2', { text: `Success ${(100 * (s.success_rate ?? 0)).toFixed(1)}%` }),
      el('div', { class: 'small muted', text: `95% confidence interval ${(100 * lo).toFixed(1)}% to ${(100 * hi).toFixed(1)}% (Wilson)` }));
    const outcomes = el('table');
    for (const [outcome, count] of Object.entries(s.outcomes ?? {})) {
      outcomes.append(el('tr', {}, el('td', {}, statusBadge(outcome)), el('td', { class: 'num', text: String(count) })));
    }
    side.append(outcomes);
    const runs = el('table', { class: 'small' });
    const campaign = this.campaign!;
    campaign.runs.forEach((run, index) => {
      const info = header.runs![index];
      const row = el('tr', { style: `cursor:pointer;${index === campaign.selection ? 'background:#1d2a46' : ''}` },
        el('td', { text: `seed ${run.seed}` }), el('td', {}, statusBadge(run.outcome)),
        el('td', { class: 'num', text: `${info.delta_v.toFixed(2)} m/s` }));
      row.addEventListener('click', () => this.selectRun(index));
      runs.append(row);
    });
    const selected = campaign.runs[campaign.selection];
    const rebuild = el('button', { class: 'btn', type: 'button', text: 'Full replay of this run' });
    rebuild.addEventListener('click', () => this.rebuildRun(selected.seed));
    side.append(el('h2', { text: `Run with seed ${selected.seed}` }), el('div', { class: 'small muted',
      text: (header.runs![campaign.selection].abort_reason ?? '') || 'Select a run in the list or click its trajectory.' }),
    el('div', { class: 'row-actions' }, rebuild), el('h2', { text: 'All runs' }), el('div', { style: 'max-height: 240px; overflow:auto' }, runs));
  }

  private async rebuildRun(seed: number): Promise<void> {
    const header = this.replay!.header;
    const base = serverUrl();
    const command = `python -m ios_mission_planner.replay campaign-run ${this.fileName || 'campaign.iosr'} --seed ${seed} -o seed${seed}.iosr`;
    if (!base) {
      const ok = await copyText(command);
      this.toast(ok ? 'No server set: the command that rebuilds this run is copied' : command);
      return;
    }
    try {
      this.toast(`Rebuilding seed ${seed} on the server...`);
      const started = await submitCampaignRun(base, header.scenario ?? {}, header.dispersions, seed, `${header.title}: seed ${seed}`);
      const url = await follow(base, started.id, (s) => { this.ui.loading.style.display = 'block'; this.ui.loading.textContent = `${s.status} ${Math.round(100 * (s.progress ?? 0))}%`; });
      await this.openUrl(url);
    } catch (error) {
      this.fail(`The server could not rebuild the run: ${(error as Error).message}`);
    }
  }

  private async openGallery(): Promise<void> {
    await this.loadGallery();
    this.modal.open(...galleryPage(this.gallery, this.galleryError,
      (entry) => this.openUrl(entry.file).catch((error) => this.fail((error as Error).message)),
      (file) => file.arrayBuffer().then((buffer) => this.open(new Uint8Array(buffer), file.name)).catch((error) => this.fail((error as Error).message)),
      () => this.openEditor()));
  }

  private async openInfo(): Promise<void> {
    if (!this.replay) return;
    this.reference ??= await loadReference();
    this.modal.open(...infoPage(this.replay.header, this.fileName, this.bytes, this.reference ?? undefined));
  }

  private async openEditor(): Promise<void> {
    this.reference ??= await loadReference();
    const base = (this.replay?.header.scenario ?? this.reference) as Record<string, unknown> | null;
    if (!base) {
      this.modal.open(el('h1', { text: 'Design a mission' }), el('p', { text: 'Open a replay first: its scenario is the starting point.' }));
      return;
    }
    this.modal.open(...editorPage(base, this.reference ?? base, (url) => {
      this.openUrl(url).catch((error) => this.fail((error as Error).message));
    }));
  }

  // ------------------------------------------------------------------ labels

  private addLabel(text: string, position: THREE.Vector3, kind: string): void {
    const element = el('div', { class: `label ${kind}`, text });
    this.ui.labels.append(element);
    this.labels.push({ element, position, kind });
  }

  private placeLabels(): void {
    const width = this.root.clientWidth, height = this.root.clientHeight;
    const projected = new THREE.Vector3();
    const anchors: [number, number][] = [];
    for (const label of this.labels) {
      projected.copy(label.position).project(this.camera);
      const x = ((projected.x + 1) / 2) * width, y = ((1 - projected.y) / 2) * height;
      let visible = projected.z < 1 && Math.abs(projected.x) < 1.05 && Math.abs(projected.y) < 1.05 && this.mode !== 'port';
      if (label.kind !== 'hold') anchors.push([x, y]);
      else if (anchors.some(([ax, ay]) => Math.hypot(x - ax, y - ay) < 30)) visible = false;
      if (label.kind === 'hold' && this.mode === 'orbit') visible = false;
      if (label.kind === 'grid' && this.mode !== 'approach') visible = false;
      label.element.style.display = visible ? 'block' : 'none';
      label.element.style.left = `${x}px`;
      label.element.style.top = `${y}px`;
    }
  }

  // ------------------------------------------------------------------ loop

  private resize(): void {
    const width = this.root.clientWidth, height = this.root.clientHeight;
    this.renderer.setSize(width, height, false);
    this.composer.setSize(width, height);
    this.bloom.resolution.set(width, height);
    this.camera.aspect = width / Math.max(height, 1);
    this.camera.updateProjectionMatrix();
    this.aids?.setResolution(width, height);
    this.plots.resize();
  }

  private frame(now: number): void {
    const elapsed = Math.min((now - this.lastFrame) / 1000, 0.1);
    this.lastFrame = now;
    if (this.replay && this.playing && !this.modal.isOpen) {
      this.time += elapsed * this.speed;
      if (this.time >= this.t1) { this.time = this.t1; this.setPlaying(false); }
    }
    if (this.replay) {
      if (this.campaign) this.updateCampaign(this.time); else this.update(this.time, now / 1000);
    }
    this.placeCamera();
    this.updateShadowCamera();
    this.updateEnvironment();
    this.composer.render();
    this.placeLabels();
    this.timeline?.draw(this.time);
    if (this.layers.plots) this.plots.draw(this.time);
    this.ui.clock.textContent = `${formatClock(this.time)} / ${formatClock(this.t1)}`;
    document.body.dataset.ready = this.replay ? '1' : '0';
    requestAnimationFrame((t) => this.frame(t));
  }

  private readonly scratch = { v: [0, 0, 0, 0, 0, 0], q: [0, 0, 0, 1], c: [0, 0, 0, 0, 0, 0], s: [0, 0, 0] };

  private update(time: number, clock: number): void {
    const ch = this.ch;
    const [k, f] = this.index!.locate(time);
    const s = this.scratch;

    // the servicer
    vectorAt(ch.rel_pos!, k, f, s.v, 3);
    lvlhArrayToScene(s.v, 0, this.deputyPosition);
    if (ch.att) bodyToSceneQuaternion(quaternionAt(ch.att, k, f, s.q), this.deputyQuaternion);
    this.range = this.deputyPosition.length();
    if (this.deputy) {
      this.deputy.group.position.copy(this.deputyPosition);
      this.deputy.group.quaternion.copy(this.deputyQuaternion);
    }
    if (this.chief) {
      if (ch.chief_att) bodyToSceneQuaternion(quaternionAt(ch.chief_att, k, f, s.q), this.chief.group.quaternion);
      else this.chief.group.quaternion.copy(LVLH_TO_SCENE_Q);
    }

    // the Sun and the Earth
    if (ch.sun) {
      vectorAt(ch.sun, k, f, s.s, 3);
      lvlhArrayToScene(s.s, 0, this.sunScene).normalize();
    }
    const illumination = ch.illum ? scalarAt(ch.illum, k, f) : ch.eclipse ? 1 - ch.eclipse.data[k] : 1;
    const frame = this.replay!.header.frame;
    if (ch.chief_eci && frame) {
      vectorAt(ch.chief_eci, k, f, s.v, 6);
      const theta = frame.gmst0 + frame.earth_rate * time;
      this.earth.update(s.v, theta, this.sunScene, illumination);
      if (Math.abs(time - this.lastOrbitUpdate) > 30 || this.lastOrbitUpdate < -1e8) {
        this.lastOrbitUpdate = time;
        const deputyEci = deputyInertial(s.v, vectorAt(ch.rel_pos!, k, f, [0, 0, 0], 3));
        const velocity = ch.rel_vel ? vectorAt(ch.rel_vel, k, f, [0, 0, 0], 3) : [0, 0, 0];
        // inertial velocity of the deputy: chief velocity plus relative velocity and the rotation of the frame
        const n = frame.mean_motion;
        const rel = vectorAt(ch.rel_pos!, k, f, [0, 0, 0], 3);
        const vLvlh = [velocity[0] - n * rel[1], velocity[1] + n * rel[0], velocity[2]];
        const r = new THREE.Vector3(s.v[0], s.v[1], s.v[2]).normalize();
        const v = new THREE.Vector3(s.v[3], s.v[4], s.v[5]);
        const h = new THREE.Vector3().crossVectors(r, v).normalize();
        const y = new THREE.Vector3().crossVectors(h, r);
        const deputyState = [deputyEci.x, deputyEci.y, deputyEci.z,
          s.v[3] + 1e-3 * (r.x * vLvlh[0] + y.x * vLvlh[1] + h.x * vLvlh[2]),
          s.v[4] + 1e-3 * (r.y * vLvlh[0] + y.y * vLvlh[1] + h.y * vLvlh[2]),
          s.v[5] + 1e-3 * (r.z * vLvlh[0] + y.z * vLvlh[1] + h.z * vLvlh[2])];
        this.earth.updateOrbits(s.v, this.range > 200 ? deputyState : null, frame.mu);
        this.earth.updateGroundTrack(s.v, theta, frame.earth_rate, frame.mean_motion);
      }
    } else {
      this.earth.inertial.position.set(0, -6.878e6, 0);
    }
    this.sunLight.intensity = 3.2 * illumination;
    const day = 0.5 * (1 + this.sunScene.y);
    this.earthshine.intensity = 0.06 + 0.75 * day;

    // guidance and navigation aids
    if (this.aids) {
      this.aids.setProgress(k);
      if (ch.est_pos) {
        vectorAt(ch.est_pos, k, f, s.v, 3);
        const estimate = lvlhArrayToScene(s.v, 0, new THREE.Vector3());
        const cov = ch.est_cov ? vectorAt(ch.est_cov, k, f, s.c, 6) : null;
        this.aids.setEstimate(estimate, cov);
      }
      const valid = ch.meas_valid ? ch.meas_valid.data[k] === 1 : true;
      if (this.deputy) {
        const from = this.deputy.sensorFront.clone().applyQuaternion(this.deputyQuaternion).add(this.deputyPosition);
        // a cooperative chief carries a target; at a tumbling one the sensor tracks its center
        const tumbling = Boolean(this.replay!.header.geometry?.tumbling);
        const target = tumbling ? undefined : this.replay!.header.geometry?.chief?.target_position as number[] | undefined;
        const to = target ? lvlhToScene(target[0], target[1], target[2]) : new THREE.Vector3();
        if (this.chief && ch.chief_att) to.applyQuaternion(this.chief.group.quaternion.clone().multiply(LVLH_TO_SCENE_Q.clone().invert()));
        this.aids.setLineOfSight(from, to, valid, this.layers.sensor && this.range < 400 && this.mode !== 'port');
        const boresight = new THREE.Vector3(...((this.replay!.header.geometry?.deputy?.sensor_boresight as number[]) ?? [1, 0, 0]));
        this.aids.placeFov(this.deputy.sensorFront, boresight.normalize(), this.range - 1.2);
        this.aids.fov.visible = this.layers.sensor && (this.mode === 'overview' || this.mode === 'side') && this.range < 60;
      }
    }
    if (this.ghost && ch.att_cmd) {
      this.ghost.position.copy(this.deputyPosition);
      bodyToSceneQuaternion(quaternionAt(ch.att_cmd, k, f, s.q), this.ghost.quaternion);
      this.ghost.visible = this.layers.ghost && this.range < 300 && this.mode !== 'port';
    }

    // thrusters
    const thrust = ch.thrust ? vectorAt(ch.thrust, k, 0, [0, 0, 0], 3) : [0, 0, 0];
    const maxThrust = Number(this.replay!.header.geometry?.deputy?.max_thrust ?? 1);
    if (this.deputy) {
      for (const plume of this.deputy.plumes) {
        const level = Math.min(Math.max((thrust[plume.thruster.axis] * plume.thruster.sign) / maxThrust, 0), 1);
        const on = this.layers.plumes && level > 0.02;
        plume.mesh.visible = on;
        if (on) {
          plume.material.uniforms.level.value = 0.35 + 0.65 * level;
          plume.material.uniforms.time.value = clock;
          plume.mesh.scale.set(0.6 + 0.6 * level, 0.5 + 0.9 * level, 0.6 + 0.6 * level);
        }
      }
    }
    if (this.chiefGhost && ch.chief_att_est) {
      const q = quaternionAt(ch.chief_att_est, k, 0, s.q);
      const known = Number.isFinite(q[0]);
      this.chiefGhost.visible = known && this.layers.estimate && this.mode !== 'port';
      if (known) bodyToSceneQuaternion(q, this.chiefGhost.quaternion);
    }
    this.drawKeypoints(k);
    if (this.plumeArrow && ch.plume_force) {
      const force = vectorAt(ch.plume_force, k, 0, [0, 0, 0], 3);
      const magnitude = Math.hypot(force[0], force[1], force[2]);
      this.plumeArrow.visible = magnitude > 1e-5 && this.layers.plumes && this.mode !== 'port';
      if (this.plumeArrow.visible) {
        const port = this.replay!.header.geometry!.chief.port_position as number[];
        this.plumeArrow.position.copy(lvlhToScene(port[0], port[1], port[2]));
        this.plumeArrow.setDirection(lvlhArrayToScene(force, 0, new THREE.Vector3()).normalize());
        this.plumeArrow.setLength(Math.min(0.4 + 60 * magnitude, 4), 0.25, 0.14);
      }
    }
    if (ch.capture_stroke && this.deputy) {
      const stroke = scalarAt(ch.capture_stroke, k, f);
      const axis = new THREE.Vector3(...(this.replay!.header.geometry!.deputy.port_axis as number[])).normalize();
      this.deputy.port.ring.position.copy(axis.multiplyScalar(-stroke));
    }

    this.updateHud(k, f, thrust, maxThrust, illumination);
    this.ui.side.style.display = time >= this.t1 - 0.5 || !this.playing ? 'block' : 'none';
  }

  private updateHud(k: number, f: number, thrust: number[], maxThrust: number, illumination: number): void {
    const ch = this.ch;
    const header = this.replay!.header;
    const phaseId = ch.phase ? ch.phase.data[k] : -1;
    const phase = (header.phases ?? []).find((p) => p.id === phaseId);
    const rows: [string, string][] = [];
    const axial = ch.port_axial ? scalarAt(ch.port_axial, k, f) : this.range;
    rows.push(['Port to port', formatDistance(axial)]);
    if (ch.port_closing) rows.push(['Closing speed', formatSpeed(scalarAt(ch.port_closing, k, f))]);
    if (ch.port_lateral) {
      const v = vectorAt(ch.port_lateral, k, f, [0, 0], 2);
      rows.push(['Lateral offset', formatDistance(Math.hypot(v[0], v[1]))]);
    }
    if (ch.att_err) rows.push(['Pointing error', `${(scalarAt(ch.att_err, k, f) * 180 / Math.PI).toFixed(2)}°`]);
    if (ch.est_pos && ch.rel_pos) {
      const e = vectorAt(ch.est_pos, k, f, [0, 0, 0], 3), p = vectorAt(ch.rel_pos, k, f, [0, 0, 0], 3);
      rows.push(['Navigation error', formatDistance(Math.hypot(e[0] - p[0], e[1] - p[1], e[2] - p[2]))]);
    }
    if (ch.dv) rows.push(['Δv spent', `${scalarAt(ch.dv, k, f).toFixed(2)} m/s`]);
    if (ch.wheel_h) {
      const limit = Number((header.scenario as any)?.deputy?.wheels?.max_momentum ?? 1);
      const h = vectorAt(ch.wheel_h, k, f, [0, 0, 0], 3);
      rows.push(['Wheels', `${(100 * Math.max(...h.map(Math.abs)) / limit).toFixed(0)}%`]);
    }
    rows.push(['Lighting', illumination >= 0.999 ? 'sunlit' : illumination <= 0.001 ? 'eclipse' : `penumbra ${(100 * illumination).toFixed(0)}%`]);
    if (ch.meas_valid) rows.push(['Relative sensor', ch.meas_valid.data[k] ? 'measuring' : 'no measurement']);
    if (ch.plume_force) {
      const force = vectorAt(ch.plume_force, k, 0, [0, 0, 0], 3);
      rows.push(['Plume on target', `${(1000 * Math.hypot(force[0], force[1], force[2])).toFixed(1)} mN`]);
    }
    if (ch.chief_att && ch.chief_att_est) {
      const a = quaternionAt(ch.chief_att, k, f, [0, 0, 0, 1]), b = quaternionAt(ch.chief_att_est, k, 0, [0, 0, 0, 1]);
      if (Number.isFinite(b[0])) {
        const dot = Math.min(Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]), 1);
        rows.push(['Target attitude error', `${(2 * Math.acos(dot) * 180 / Math.PI).toFixed(2)}°`]);
      } else rows.push(['Target attitude', 'not yet estimated']);
    }
    if (ch.pose_pixels) {
      const count = ch.pose_pixels.shape[1];
      let seen = 0;
      for (let j = 0; j < count; j++) if (Number.isFinite(ch.pose_pixels.data[(k * count + j) * 2])) seen++;
      rows.push(['Keypoints detected', `${seen} of ${count}`]);
    }

    const hud = this.ui.hud;
    clear(hud);
    const pill = el('span', { class: 'phase-pill', text: phase?.label ?? '' });
    pill.style.background = phase?.color ?? '#8d99ab';
    const table = el('table');
    for (const [name, value] of rows) table.append(el('tr', {}, el('td', { text: name }), el('td', { text: value })));
    const thrusters = el('div', { class: 'thrusters' });
    for (const [axis, sign, name] of [[0, 1, '+X'], [0, -1, '-X'], [1, 1, '+Y'], [1, -1, '-Y'], [2, 1, '+Z'], [2, -1, '-Z']] as [number, number, string][]) {
      thrusters.append(el('div', { class: thrust[axis] * sign > 0.02 * maxThrust ? 'on' : '', text: name }));
    }
    hud.append(pill, table, thrusters);

    if (this.mode === 'port') {
      this.ui.readout.textContent = `range ${formatDistance(axial)}   ${ch.meas_valid && !ch.meas_valid.data[k] ? 'NO MEASUREMENT' : 'tracking'}`;
    }
  }

  private updateCampaign(time: number): void {
    const campaign = this.campaign!;
    const run = campaign.runs[Math.max(campaign.selection, 0)];
    const [k, f] = campaign.locate(run, time);
    const next = Math.min(k + 1, run.end - 1);
    const p = campaign.position, q = campaign.attitude;
    const lerp = (a: number, b: number) => a + f * (b - a);
    const position = [lerp(p[3 * k], p[3 * next]), lerp(p[3 * k + 1], p[3 * next + 1]), lerp(p[3 * k + 2], p[3 * next + 2])];
    lvlhArrayToScene(position, 0, this.deputyPosition);
    const quaternion = [q[4 * k], q[4 * k + 1], q[4 * k + 2], q[4 * k + 3]];
    bodyToSceneQuaternion(quaternion, this.deputyQuaternion);
    this.range = this.deputyPosition.length();
    if (this.deputy) {
      this.deputy.group.position.copy(this.deputyPosition);
      this.deputy.group.quaternion.copy(this.deputyQuaternion);
      for (const plume of this.deputy.plumes) plume.mesh.visible = false;
    }
    if (this.chief) this.chief.group.quaternion.copy(LVLH_TO_SCENE_Q);
    if (this.ghost) this.ghost.visible = false;
    this.earth.inertial.position.set(0, -6.878e6, 0);
    this.sunScene.set(0.4, 0.7, 0.6).normalize();
    this.sunLight.intensity = 3.2;
    this.earthshine.intensity = 0.6;

    const phases = this.replay!.header.phases ?? [];
    const phase = phases.find((ph) => ph.id === campaign.phase[k]);
    clear(this.ui.hud);
    const pill = el('span', { class: 'phase-pill', text: phase?.label ?? '' });
    pill.style.background = phase?.color ?? '#8d99ab';
    const table = el('table');
    table.append(el('tr', {}, el('td', { text: 'Run' }), el('td', { text: `seed ${run.seed}` })),
      el('tr', {}, el('td', { text: 'Outcome' }), el('td', {}, statusBadge(run.outcome))),
      el('tr', {}, el('td', { text: 'Distance' }), el('td', { text: formatDistance(this.range) })));
    this.ui.hud.append(pill, table, el('div', { class: 'small muted', style: 'margin-top:6px',
      text: 'Coarse samples of each run; ask for the full replay of a run in the panel on the right.' }));
    void hideTooltip;
  }

  /**
   * The image of the camera at this instant, rendered with its intrinsics,
   * and its label: the true pose of the target in the camera frame and the
   * pixels of its keypoints, as the pose-estimation datasets give them.
   */
  private saveCameraFrame(): void {
    const header = this.replay?.header;
    const geometry = header?.geometry;
    const pose = geometry?.pose_camera;
    if (!header || !geometry || !pose || !this.index || !this.deputy) return;
    const [k, f] = this.index.locate(this.time);
    const ch = this.ch;
    const truth = cameraLabel(header, quaternionAt(ch.att!, k, f, [0, 0, 0, 1]),
      ch.chief_att ? quaternionAt(ch.chief_att, k, f, [0, 0, 0, 1]) : null, vectorAt(ch.rel_pos!, k, f, [0, 0, 0], 3));
    if (!truth) return;
    const label = {
      time: this.time, run: header.title, scenario_hash: header.scenario_hash,
      camera: { focal_px: pose.focal, width: pose.width, height: pose.height, frame: 'x right, y down, z along the boresight' },
      rotation_chief_to_camera: truth.rotation,
      translation_m: truth.translation,
      keypoints_body_m: geometry.keypoints ?? [],
      keypoints_px: truth.keypoints,
    };

    // render the sensor view at the size and field of view of the camera
    const width = this.root.clientWidth, height = this.root.clientHeight;
    const aspect = this.camera.aspect;
    this.renderer.setSize(pose.width, pose.height, false);
    this.camera.aspect = pose.width / pose.height;
    this.camera.fov = 2 * THREE.MathUtils.radToDeg(Math.atan(pose.height / 2 / pose.focal));
    this.camera.updateProjectionMatrix();
    this.renderer.render(this.scene, this.camera);
    const image = this.renderer.domElement.toDataURL('image/png');
    this.renderer.setSize(width, height, false);
    this.camera.aspect = aspect;
    this.camera.updateProjectionMatrix();

    const stem = `frame_${Math.round(this.time)}s`;
    const link = el('a', { href: image, download: `${stem}.png` });
    document.body.append(link); link.click(); link.remove();
    download(`${stem}.json`, JSON.stringify(label, null, 1), 'application/json');
    this.toast(`Saved ${stem}.png and ${stem}.json`);
  }

  /** The keypoints that the camera detected, over the sensor view. */
  private drawKeypoints(k: number): void {
    const canvas = this.ui.keypoints as HTMLCanvasElement;
    const pixels = this.ch.pose_pixels;
    const camera = this.replay?.header.geometry?.pose_camera as { width: number; height: number } | undefined;
    const show = this.mode === 'port' && pixels && camera;
    canvas.style.display = show ? 'block' : 'none';
    if (!show) return;
    const width = this.root.clientWidth, height = this.root.clientHeight;
    if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
    const g = canvas.getContext('2d')!;
    g.clearRect(0, 0, width, height);
    const count = pixels.shape[1];
    // a square image whose vertical field of view is the one of the view
    const scale = (height / 2) / (camera.height / 2);
    g.strokeStyle = 'rgba(120,255,160,0.9)';
    g.lineWidth = 1.5;
    for (let j = 0; j < count; j++) {
      const u = pixels.data[(k * count + j) * 2], v = pixels.data[(k * count + j) * 2 + 1];
      if (!Number.isFinite(u)) continue;
      const x = width / 2 + (u - camera.width / 2) * scale, y = height / 2 + (v - camera.height / 2) * scale;
      g.beginPath(); g.arc(x, y, 5, 0, Math.PI * 2); g.stroke();
      g.beginPath(); g.moveTo(x - 8, y); g.lineTo(x - 5, y); g.moveTo(x + 5, y); g.lineTo(x + 8, y); g.stroke();
    }
  }

  private placeCamera(): void {
    const camera = this.camera;
    camera.up.set(0, 1, 0);
    const earthCenter = this.earth.inertial.position;
    let fov = 45;
    if (this.mode === 'chase' && this.deputy) {
      const offset = new THREE.Vector3(-7 * this.zoom, 0, 2.4 * this.zoom).applyQuaternion(this.deputyQuaternion);
      camera.position.copy(this.deputyPosition).add(offset);
      camera.position.y += 2.2 * this.zoom;
      this.focus.set(6, 0, 0).applyQuaternion(this.deputyQuaternion).add(this.deputyPosition);
    } else if (this.mode === 'port' && this.deputy) {
      const half = Number(this.replay?.header.geometry?.deputy?.sensor_fov_deg ?? 20);
      fov = 2 * half;
      const front = this.deputy.sensorFront.clone();
      const boresight = new THREE.Vector3(...((this.replay?.header.geometry?.deputy?.sensor_boresight as number[]) ?? [1, 0, 0])).normalize();
      camera.position.copy(front).addScaledVector(boresight, 0.01).applyQuaternion(this.deputyQuaternion).add(this.deputyPosition);
      this.focus.copy(front).addScaledVector(boresight, 100).applyQuaternion(this.deputyQuaternion).add(this.deputyPosition);
      camera.up.set(0, 0, 1).applyQuaternion(this.deputyQuaternion);
    } else {
      let target: THREE.Vector3, distance: number;
      if (this.mode === 'orbit') {
        target = earthCenter.clone();
        distance = 3.4 * this.earth.radius * this.zoom;
      } else if (this.mode === 'approach') {
        target = this.trajectoryCenter.clone();
        distance = 1.25 * this.trajectoryExtent * this.zoom;
      } else {
        target = this.deputyPosition.clone().multiplyScalar(0.5);
        distance = Math.max(8, 1.5 * this.range) * this.zoom;
      }
      // zooming far out turns the view toward the Earth
      if (this.mode !== 'orbit') {
        const blend = THREE.MathUtils.smoothstep(Math.log10(distance), 5.2, 6.9);
        target.lerp(earthCenter, blend);
      }
      const az = this.mode === 'side' ? 0 : this.azimuth, el_ = this.mode === 'side' ? 0 : this.elevation;
      camera.position.set(
        target.x + distance * Math.sin(az) * Math.cos(el_),
        target.y + distance * Math.sin(el_),
        target.z + distance * Math.cos(az) * Math.cos(el_),
      );
      this.focus.copy(target);
    }
    camera.fov = fov;
    const distance = camera.position.distanceTo(this.focus);
    // orbits and ground track only where they help: seen from afar
    const far = distance > 1500 || this.mode === 'orbit' || this.mode === 'approach';
    this.earth.orbits.visible = this.layers.orbits && far;
    this.earth.groundTrack.visible = this.layers.orbits && far;
    if (this.aids) this.aids.grid.visible = this.mode === 'approach' && this.layers.trajectory;
    camera.near = Math.max(0.01, Math.min(distance * 0.002, 1000));
    camera.far = 5e10;
    camera.lookAt(this.focus);
    camera.updateProjectionMatrix();
  }

  private updateShadowCamera(): void {
    if (!this.layers.shadows) return;
    const center = this.range < 60 ? this.deputyPosition.clone().multiplyScalar(0.5) : new THREE.Vector3();
    const extent = this.range < 60 ? Math.max(6, this.range * 0.6 + 5) : 8;
    this.sunLight.target.position.copy(center);
    this.sunLight.position.copy(center).addScaledVector(this.sunScene, 80);
    const shadow = this.sunLight.shadow.camera;
    shadow.left = -extent; shadow.right = extent; shadow.top = extent; shadow.bottom = -extent;
    shadow.near = 1; shadow.far = 160;
    shadow.updateProjectionMatrix();
  }

  /**
   * Light reflected by the shiny surfaces: the Earth fills the lower half of
   * the sky, bright on the day side; the upper half is black.
   */
  private updateEnvironment(): void {
    const level = Math.round((0.5 * (1 + this.sunScene.y)) * 20) / 20;
    if (level === this.environmentLevel) return;
    this.environmentLevel = level;
    const canvas = document.createElement('canvas');
    canvas.width = 128; canvas.height = 64;
    const g = canvas.getContext('2d')!;
    const gradient = g.createLinearGradient(0, 0, 0, 64);
    const earth = Math.round(40 + 150 * level);
    gradient.addColorStop(0, '#010204');
    gradient.addColorStop(0.47, '#060a14');
    gradient.addColorStop(0.53, `rgb(${earth * 0.55},${earth * 0.72},${earth})`);
    gradient.addColorStop(1, `rgb(${earth * 0.5},${earth * 0.62},${earth * 0.85})`);
    g.fillStyle = gradient;
    g.fillRect(0, 0, 128, 64);
    const texture = new THREE.CanvasTexture(canvas);
    texture.mapping = THREE.EquirectangularReflectionMapping;
    texture.colorSpace = THREE.SRGBColorSpace;
    const target = this.pmrem.fromEquirectangular(texture);
    this.scene.environment?.dispose();
    this.scene.environment = target.texture;
    this.scene.environmentIntensity = 0.8;
    texture.dispose();
  }
}

function root(parent: HTMLElement, ...children: HTMLElement[]): void {
  parent.append(...children);
}
