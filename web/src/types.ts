export type Vec2 = readonly [number, number];
export type Vec3 = readonly [number, number, number];
export type Mat3 = readonly [Vec3, Vec3, Vec3];
export type NetName = 'PWR' | 'GND';
export type Side = 'top' | 'bottom';

export interface Anchor {
  face: number;
  pos: Vec2;
}

export interface Hinge {
  side: number;
  a: Vec2;
  b: Vec2;
  foldAngle: number;
}

export interface FaceSide {
  kind: 'hinge' | 'seam';
  partnerFace: number;
  partnerSide: number;
}

export interface Face {
  id: number;
  role: 'centre' | 'flap';
  parent?: number;  // absent in older results
  flat: readonly Vec2[];
  folded: readonly Vec3[];
  rotation: Mat3;
  offset: Vec3;
  sides: readonly FaceSide[];
  hinge: Hinge | null;
}

export interface FieldSample {
  face: number;
  pos: Vec2;
  dirs: readonly [Vec2, Vec2];
}

export interface Lane {
  face: number;
  family: 0 | 1;
  value: number;
  points: readonly Vec2[];
}

export interface Hole {
  id: number;
  face: number;
  pos: Vec2;
  net: NetName | null;
  through: boolean;  // the cable goes through, not just over it
}

export interface HingeSlot {
  id: number;
  flap: number;
  pos: Vec2;
  net: NetName | null;
}

export interface PogoPair {
  id: number;
  seam: number;
  connector: number;
  index: number;
  pin: Anchor;
  pad: Anchor;
  pos3d: Vec3;
  base3d: Vec3;
  riser: number;
  axisAngle: number;
  net: NetName | null;
}

export interface Housing {
  face: number;
  pos: Vec2;
  dir: Vec2;
}

export interface PogoConnector {
  id: number;
  seam: number;
  pins: number;
  male: Housing;
  female: Housing;
  length: number;  // male flange
  width: number;
  femaleLength: number;
  femaleWidth: number;
  maleHeight: number;
  femaleHeight: number;
  magnetDiameter: number;
  magnetOffset: number;
  standoff: number;  // pad tile to mating face
  pairs: readonly number[];
  pinNets: readonly (NetName | null)[];
  used: boolean;
}

export interface Component {
  id: string;
  kind: 'led' | 'battery';
  face: number;
  pos: Vec2;
  footprint: string;
  axis: Vec2;  // footprint x direction on the face
  body: Vec2;  // courtyard size along and across the axis
  pads: readonly { net: NetName; pos: Vec2; size: Vec2; round: boolean }[];
}

export interface Segment {
  kind: 'run' | 'through' | 'hinge' | 'pogo' | 'pad' | 'inside';
  side: Side | null;
  a: Anchor;
  b: Anchor;
}

export interface Net {
  name: NetName;
  length: number;
  holePaths: readonly (readonly number[])[];
  segments: readonly Segment[];
}

export interface ThreadStep {
  action: 'solder' | 'lay' | 'pass' | 'end';
  label: string;
  at: Anchor;
  side: Side | null;
  length: number;
}

export interface ThreadCable {
  length: number;
  steps: readonly ThreadStep[];
}

export interface NetThreading {
  net: NetName;
  cables: readonly ThreadCable[];
}

export interface NetVerification {
  name: NetName;
  terminals: number;
  reached: number;
  connected: boolean;
}

export interface Verification {
  ok: boolean;
  nets: readonly NetVerification[];
  shorts: readonly string[];
  messages: readonly string[];
}

export interface RouteResult {
  version: 1;
  params: Record<string, number | readonly number[]>;
  faces: readonly Face[];
  field: readonly FieldSample[];
  lanes: readonly Lane[];
  holes: readonly Hole[];
  hingeSlots: readonly HingeSlot[];
  pogoPairs: readonly PogoPair[];
  pogoConnectors: readonly PogoConnector[];
  components: readonly Component[];
  nets: readonly Net[];
  threading: readonly NetThreading[];
  verification: Verification;
  stats: { iterations: number; fieldMethod?: string; notes: readonly string[] };
}

export interface RouteParams {
  L: number;
  wPogo: number;
  wConnector: number;
  pogoPins: SeamPins;
}

// pins per connector on each joint: the three seams, then the three hinges
export type SeamPins = [number, number, number, number, number, number];
