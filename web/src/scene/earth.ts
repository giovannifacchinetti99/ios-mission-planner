// The Earth, its atmosphere, the stars and the Sun.
//
// The Earth is placed exactly: its center and its inertial orientation come
// from the inertial state of the chief, its rotation from the sidereal
// angle at the epoch of the run. The ground under the spacecraft is
// therefore the real ground at that time, and the clouds are those of the
// day of the reference epoch, taken from the true-colour mosaics of NASA's
// satellites (see web/tools/make_textures.py).

import * as THREE from 'three';
import { SPHERE_TO_EARTH_FIXED, earthFixedToInertial, inertialToScene, orbitPoints } from '../math/frames';
import { fallbackEarthTexture, glowTexture, seededRandom } from './textures';

export interface EarthTextureUrls {
  earth_day?: string;
  earth_night?: string;
  earth_clouds_water?: string;
}

const EARTH_VERTEX = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
varying vec2 vUv;
varying vec3 vNormalW;
varying vec3 vPositionW;
void main() {
  vUv = uv;
  vec4 world = modelMatrix * vec4(position, 1.0);
  vPositionW = world.xyz;
  vNormalW = normalize(mat3(modelMatrix) * normal);
  gl_Position = projectionMatrix * viewMatrix * world;
  #include <logdepthbuf_vertex>
}`;

const EARTH_FRAGMENT = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_fragment>
uniform sampler2D dayMap;
uniform sampler2D nightMap;
uniform sampler2D maskMap;
uniform float hasNight;
uniform float hasMask;
uniform vec3 sunDirection;
uniform float sunIntensity;
uniform float cloudOpacity;
uniform float nightLights;
varying vec2 vUv;
varying vec3 vNormalW;
varying vec3 vPositionW;

void main() {
  #include <logdepthbuf_fragment>
  vec3 n = normalize(vNormalW);
  vec3 v = normalize(cameraPosition - vPositionW);
  float ndl = dot(n, sunDirection);
  float lit = max(ndl, 0.0);
  float dayside = smoothstep(-0.12, 0.10, ndl);

  vec3 day = texture2D(dayMap, vUv).rgb;
  vec2 masks = hasMask > 0.5 ? texture2D(maskMap, vUv).rg : vec2(0.0, 0.0);
  float cloud = clamp(masks.r * cloudOpacity, 0.0, 1.0);
  float water = masks.g;

  // surface: diffuse, with the clouds dimming what is under them
  vec3 surface = day * (lit * 1.05 + 0.006) * (1.0 - 0.35 * cloud);

  // sun glint on the oceans, a Blinn-Phong lobe outside the clouds
  vec3 h = normalize(sunDirection + v);
  float glint = pow(max(dot(n, h), 0.0), 220.0) * 1.6 + pow(max(dot(n, h), 0.0), 20.0) * 0.05;
  surface += vec3(1.0, 0.93, 0.80) * glint * water * (1.0 - cloud) * lit;

  // clouds, lit by the Sun, a little bluish in the twilight
  vec3 cloudColor = vec3(0.92, 0.93, 0.96) * (lit * 0.92 + 0.003);
  vec3 color = mix(surface, cloudColor, cloud);

  // the low Sun reddens the light near the terminator
  float twilight = exp(-pow(ndl * 10.0, 2.0));
  color *= mix(vec3(1.0), vec3(1.0, 0.66, 0.45), twilight * 0.35 * dayside);

  color *= sunIntensity;

  // city lights on the night side, hidden by the clouds
  if (hasNight > 0.5) {
    vec3 lights = texture2D(nightMap, vUv).rgb;
    color += lights * nightLights * (1.0 - dayside) * (1.0 - 0.85 * cloud);
  }

  // haze of the atmosphere toward the limb, on the day side
  float mu = max(dot(n, v), 0.0);
  float haze = pow(1.0 - mu, 6.0);
  vec3 sky = vec3(0.22, 0.45, 0.95) * smoothstep(-0.25, 0.35, ndl) * sunIntensity;
  color = mix(color, sky * 0.8, haze * 0.35);

  gl_FragColor = vec4(color, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

const ATMOSPHERE_VERTEX = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
varying vec3 vPositionW;
void main() {
  vec4 world = modelMatrix * vec4(position, 1.0);
  vPositionW = world.xyz;
  gl_Position = projectionMatrix * viewMatrix * world;
  #include <logdepthbuf_vertex>
}`;

// Light scattered toward the camera along its line of sight through a
// shell of uniform density, stopped by the planet; computed in units of
// the radius of the Earth to keep single-precision arithmetic accurate.
const ATMOSPHERE_FRAGMENT = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_fragment>
uniform vec3 center;
uniform float radius;
uniform float shell;
uniform vec3 sunDirection;
uniform float sunIntensity;
varying vec3 vPositionW;

vec2 sphere(vec3 o, vec3 d, float r) {
  float b = dot(o, d);
  float c = dot(o, o) - r * r;
  float disc = b * b - c;
  if (disc < 0.0) return vec2(1e9, -1e9);
  float s = sqrt(disc);
  return vec2(-b - s, -b + s);
}

void main() {
  #include <logdepthbuf_fragment>
  vec3 o = (cameraPosition - center) / radius;
  vec3 d = normalize(vPositionW - cameraPosition);
  vec2 outer = sphere(o, d, shell);
  vec2 inner = sphere(o, d, 1.0);
  float t0 = max(outer.x, 0.0);
  float t1 = outer.y;
  if (inner.x > 0.0 && inner.x < 1e8) t1 = min(t1, inner.x);
  float path = max(t1 - t0, 0.0);
  if (path <= 0.0) discard;

  vec3 middle = o + d * (0.5 * (t0 + t1));
  float sun = dot(normalize(middle), sunDirection);
  float lit = smoothstep(-0.05, 0.22, sun);
  float depth = 1.0 - exp(-path * 24.0);
  // blue in daylight, orange where the light grazes the terminator
  vec3 rayleigh = vec3(0.26, 0.52, 1.0);
  vec3 sunset = vec3(1.0, 0.45, 0.18);
  float grazing = exp(-pow(sun * 8.0, 2.0));
  vec3 color = mix(rayleigh, sunset, grazing * 0.7) * depth * lit * 1.0 * sunIntensity;
  float alpha = clamp(depth * lit, 0.0, 1.0);
  gl_FragColor = vec4(color, alpha);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

const STAR_VERTEX = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
attribute float brightness;
attribute vec3 tint;
uniform float pixelRatio;
uniform float visibility;
varying vec3 vColor;
void main() {
  vColor = tint * brightness * visibility;
  gl_PointSize = (1.0 + 2.6 * brightness) * pixelRatio;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  #include <logdepthbuf_vertex>
}`;

const STAR_FRAGMENT = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_fragment>
varying vec3 vColor;
void main() {
  #include <logdepthbuf_fragment>
  vec2 p = gl_PointCoord - 0.5;
  float r = length(p) * 2.0;
  float a = smoothstep(1.0, 0.0, r);
  gl_FragColor = vec4(vColor * a * 1.6, a);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

/** Colour of a star of a given temperature [K], approximately. */
function starColor(temperature: number): THREE.Color {
  const t = temperature / 100;
  let r: number, g: number, b: number;
  if (t <= 66) {
    r = 255;
    g = 99.47 * Math.log(t) - 161.12;
    b = t <= 19 ? 0 : 138.52 * Math.log(t - 10) - 305.04;
  } else {
    r = 329.7 * Math.pow(t - 60, -0.1332);
    g = 288.12 * Math.pow(t - 60, -0.0755);
    b = 255;
  }
  const clamp = (x: number) => Math.min(Math.max(x, 0), 255) / 255;
  return new THREE.Color(clamp(r), clamp(g), clamp(b));
}

export class EarthSystem {
  readonly radius: number;
  /** Earth-centered, oriented with the inertial axes; positioned each frame. */
  readonly inertial = new THREE.Group();
  /** Child of inertial, turned by the sidereal angle. */
  readonly earthFixed = new THREE.Group();
  readonly earth: THREE.Mesh;
  readonly atmosphere: THREE.Mesh;
  readonly stars: THREE.Points;
  readonly sun: THREE.Sprite;
  readonly orbits = new THREE.Group();
  readonly groundTrack: THREE.Line;
  private readonly earthMaterial: THREE.ShaderMaterial;
  private readonly atmosphereMaterial: THREE.ShaderMaterial;
  private readonly starMaterial: THREE.ShaderMaterial;
  private chiefOrbit: THREE.Line;
  private deputyOrbit: THREE.Line;
  readonly center = new THREE.Vector3();
  private readonly toScene = new THREE.Matrix4();
  private readonly rotation = new THREE.Matrix4();

  constructor(radiusMeters: number) {
    this.radius = radiusMeters;
    this.inertial.name = 'inertial';
    this.earthFixed.name = 'earth-fixed';
    this.inertial.add(this.earthFixed);

    this.earthMaterial = new THREE.ShaderMaterial({
      uniforms: {
        dayMap: { value: fallbackEarthTexture() },
        nightMap: { value: null },
        maskMap: { value: null },
        hasNight: { value: 0 },
        hasMask: { value: 0 },
        sunDirection: { value: new THREE.Vector3(1, 0, 0) },
        sunIntensity: { value: 1 },
        cloudOpacity: { value: 1 },
        nightLights: { value: 1.3 },
      },
      vertexShader: EARTH_VERTEX,
      fragmentShader: EARTH_FRAGMENT,
    });
    this.earth = new THREE.Mesh(new THREE.SphereGeometry(radiusMeters, 256, 128), this.earthMaterial);
    this.earth.quaternion.setFromRotationMatrix(SPHERE_TO_EARTH_FIXED);
    this.earth.name = 'earth';
    this.earthFixed.add(this.earth);

    this.atmosphereMaterial = new THREE.ShaderMaterial({
      uniforms: {
        center: { value: new THREE.Vector3() },
        radius: { value: radiusMeters },
        shell: { value: 1 + 90e3 / radiusMeters },
        sunDirection: { value: new THREE.Vector3(1, 0, 0) },
        sunIntensity: { value: 1 },
      },
      vertexShader: ATMOSPHERE_VERTEX,
      fragmentShader: ATMOSPHERE_FRAGMENT,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
    });
    this.atmosphere = new THREE.Mesh(new THREE.SphereGeometry(radiusMeters * (1 + 90e3 / radiusMeters), 160, 80),
      this.atmosphereMaterial);
    this.atmosphere.renderOrder = 1;
    this.inertial.add(this.atmosphere);

    this.starMaterial = new THREE.ShaderMaterial({
      uniforms: { pixelRatio: { value: Math.min(window.devicePixelRatio || 1, 2) }, visibility: { value: 1 } },
      vertexShader: STAR_VERTEX,
      fragmentShader: STAR_FRAGMENT,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
    });
    this.stars = this.makeStars();
    this.inertial.add(this.stars);

    const sunMaterial = new THREE.SpriteMaterial({
      map: glowTexture(), color: new THREE.Color(6, 5.6, 4.8), transparent: true, depthWrite: false,
      blending: THREE.AdditiveBlending, sizeAttenuation: true,
    });
    this.sun = new THREE.Sprite(sunMaterial);
    this.sun.renderOrder = 2;

    const orbitMaterial = (color: number, opacity: number) =>
      new THREE.LineBasicMaterial({ color, transparent: true, opacity, depthWrite: false });
    this.chiefOrbit = new THREE.Line(new THREE.BufferGeometry(), orbitMaterial(0x7fb2ff, 0.55));
    this.deputyOrbit = new THREE.Line(new THREE.BufferGeometry(), orbitMaterial(0xffc46b, 0.55));
    this.orbits.add(this.chiefOrbit, this.deputyOrbit);
    this.inertial.add(this.orbits);

    this.groundTrack = new THREE.Line(new THREE.BufferGeometry(), orbitMaterial(0xa8d1ff, 0.6));
    this.earthFixed.add(this.groundTrack);
  }

  private makeStars(): THREE.Points {
    const random = seededRandom(17);
    const count = 6000;
    const positions = new Float32Array(count * 3);
    const brightness = new Float32Array(count);
    const tint = new Float32Array(count * 3);
    // the band of the Milky Way: the galactic plane, its pole at RA 192.9, Dec 27.1 (J2000)
    const ra = THREE.MathUtils.degToRad(192.86), dec = THREE.MathUtils.degToRad(27.13);
    const pole = new THREE.Vector3(Math.cos(dec) * Math.cos(ra), Math.cos(dec) * Math.sin(ra), Math.sin(dec));
    const distance = 1e10;
    const direction = new THREE.Vector3();
    for (let k = 0; k < count; k++) {
      // a third of the stars crowd toward the galactic plane
      for (;;) {
        const u = random() * 2 - 1, phi = random() * Math.PI * 2, s = Math.sqrt(1 - u * u);
        direction.set(s * Math.cos(phi), s * Math.sin(phi), u);
        if (k % 3 !== 0 || Math.abs(direction.dot(pole)) < 0.25 * random()) break;
      }
      positions.set([direction.x * distance, direction.y * distance, direction.z * distance], 3 * k);
      // many faint stars, few bright ones
      const magnitude = 6.5 - 7.5 * Math.pow(random(), 4.5);
      brightness[k] = Math.min(Math.pow(10, -0.4 * (magnitude - 1.0)), 1.6) * 0.75 + 0.06;
      const color = starColor(3200 + Math.pow(random(), 1.6) * 9000);
      tint.set([color.r, color.g, color.b], 3 * k);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('brightness', new THREE.BufferAttribute(brightness, 1));
    geometry.setAttribute('tint', new THREE.BufferAttribute(tint, 3));
    const points = new THREE.Points(geometry, this.starMaterial);
    points.frustumCulled = false;
    return points;
  }

  /** Load the textures; a missing one leaves the plain Earth or the feature off. */
  async loadTextures(urls: EarthTextureUrls, renderer: THREE.WebGLRenderer): Promise<boolean> {
    const loader = new THREE.TextureLoader();
    const load = (url?: string) => new Promise<THREE.Texture | null>((resolve) => {
      if (!url) { resolve(null); return; }
      loader.load(url, (texture) => resolve(texture), undefined, () => resolve(null));
    });
    const [day, night, masks] = await Promise.all([load(urls.earth_day), load(urls.earth_night),
      load(urls.earth_clouds_water)]);
    const anisotropy = renderer.capabilities.getMaxAnisotropy();
    const uniforms = this.earthMaterial.uniforms;
    if (day) {
      day.colorSpace = THREE.SRGBColorSpace;
      day.anisotropy = anisotropy;
      uniforms.dayMap.value = day;
    }
    if (night) {
      night.colorSpace = THREE.SRGBColorSpace;
      night.anisotropy = anisotropy;
      uniforms.nightMap.value = night;
      uniforms.hasNight.value = 1;
    }
    if (masks) {
      masks.colorSpace = THREE.NoColorSpace;
      masks.anisotropy = anisotropy;
      uniforms.maskMap.value = masks;
      uniforms.hasMask.value = 1;
    }
    return Boolean(day);
  }

  setCloudsVisible(visible: boolean): void {
    this.earthMaterial.uniforms.cloudOpacity.value = visible ? 1 : 0;
  }

  setAtmosphereVisible(visible: boolean): void {
    this.atmosphere.visible = visible;
  }

  /**
   * Place everything for an instant.
   *
   * @param chief inertial state of the chief [km, km/s]
   * @param theta sidereal angle [rad]
   * @param sunScene unit vector toward the Sun, scene axes
   * @param illumination fraction of the solar disc visible from the chief
   */
  update(chief: ArrayLike<number>, theta: number, sunScene: THREE.Vector3, illumination: number): void {
    inertialToScene(chief, this.toScene);
    this.center.set(-chief[0] * 1e3, -chief[1] * 1e3, -chief[2] * 1e3).applyMatrix4(this.toScene);
    this.inertial.position.copy(this.center);
    this.inertial.quaternion.setFromRotationMatrix(this.toScene);
    this.earthFixed.quaternion.setFromRotationMatrix(earthFixedToInertial(theta, this.rotation));

    const uniforms = this.earthMaterial.uniforms;
    uniforms.sunDirection.value.copy(sunScene);
    // the Earth seen from the chief is lit by the Sun even when the chief is in its shadow
    uniforms.sunIntensity.value = 1;
    this.atmosphereMaterial.uniforms.sunDirection.value.copy(sunScene);
    this.atmosphereMaterial.uniforms.center.value.copy(this.center);

    this.sun.position.copy(sunScene).multiplyScalar(4e9);
    const apparent = 4e9 * Math.tan(THREE.MathUtils.degToRad(0.27));
    this.sun.scale.setScalar(apparent * 26);
    (this.sun.material as THREE.SpriteMaterial).opacity = illumination;
    this.starMaterial.uniforms.visibility.value = 1 - 0.65 * illumination;
  }

  /** Osculating orbits of the chief and, if given, of the deputy, from inertial states [km, km/s]. */
  updateOrbits(chief: ArrayLike<number>, deputy: ArrayLike<number> | null, mu: number): void {
    const toMeters = (points: THREE.Vector3[]) => points.map((p) => p.multiplyScalar(1e3));
    this.chiefOrbit.geometry.dispose();
    this.chiefOrbit.geometry = new THREE.BufferGeometry().setFromPoints(toMeters(orbitPoints(chief, mu, 360)));
    this.deputyOrbit.visible = deputy !== null;
    if (deputy) {
      this.deputyOrbit.geometry.dispose();
      this.deputyOrbit.geometry = new THREE.BufferGeometry().setFromPoints(toMeters(orbitPoints(deputy, mu, 360)));
    }
  }

  /**
   * Ground track of the chief over the next and the previous half orbit,
   * drawn on the surface in Earth-fixed axes.
   */
  updateGroundTrack(chief: ArrayLike<number>, theta: number, earthRate: number, meanMotion: number): void {
    const r = new THREE.Vector3(chief[0], chief[1], chief[2]);
    const v = new THREE.Vector3(chief[3], chief[4], chief[5]);
    const h = new THREE.Vector3().crossVectors(r, v).normalize();
    const period = (2 * Math.PI) / meanMotion;
    const points: THREE.Vector3[] = [];
    const surface = this.radius * 1.002;
    const p = new THREE.Vector3();
    const rotate = new THREE.Matrix4();
    for (let i = 0; i <= 240; i++) {
      const tau = period * (i / 240 - 0.5);
      p.copy(r).applyAxisAngle(h, meanMotion * tau);
      // Earth-fixed coordinates of the inertial point at that time
      rotate.copy(earthFixedToInertial(theta + earthRate * tau)).transpose();
      points.push(p.clone().applyMatrix4(rotate).normalize().multiplyScalar(surface));
    }
    this.groundTrack.geometry.dispose();
    this.groundTrack.geometry = new THREE.BufferGeometry().setFromPoints(points);
  }
}
