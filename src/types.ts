import { z } from "zod";

export const EasingStyleSchema = z.enum([
  "Linear",
  "Constant",
  "Cubic",
  "CubicV2",
  "Sine",
  "Quad",
  "Quart",
  "Quint",
  "Elastic",
  "Bounce",
  "Back",
  "Exponential",
  "Circular",
]);
export type EasingStyle = z.infer<typeof EasingStyleSchema>;

export const EasingDirectionSchema = z.enum(["In", "Out", "InOut"]);
export type EasingDirection = z.infer<typeof EasingDirectionSchema>;

export const CameraAngleSchema = z.enum([
  "three_quarter",
  "front",
  "side",
  "back",
  "top",
]);
export type CameraAngle = z.infer<typeof CameraAngleSchema>;

export const ContactPinSchema = z.object({
  LeftFoot: z.boolean().optional(),
  RightFoot: z.boolean().optional(),
  LeftHand: z.boolean().optional(),
  RightHand: z.boolean().optional(),
});
export type ContactPins = z.infer<typeof ContactPinSchema>;

export const PoseInputSchema = z.object({
  joint: z.string().min(1),
  position: z.tuple([z.number(), z.number(), z.number()]).optional(),
  rotationDeg: z.tuple([z.number(), z.number(), z.number()]).optional(),
  rotationRad: z.tuple([z.number(), z.number(), z.number()]).optional(),
  quaternion: z.tuple([z.number(), z.number(), z.number(), z.number()]).optional(),
  eulerOrder: z.enum(["XYZ", "YXZ"]).optional(),
  easingStyle: EasingStyleSchema.optional(),
  easingDirection: EasingDirectionSchema.optional(),
  weight: z.number().min(0).max(10).optional(),
});

export type PoseInput = z.infer<typeof PoseInputSchema>;

export interface NormalizedPose {
  joint: string;
  position: [number, number, number];
  rotationDeg: [number, number, number];
  quaternion: [number, number, number, number];
  easingStyle: EasingStyle;
  easingDirection: EasingDirection;
  weight: number;
}

export const KeyframeInputSchema = z.object({
  time: z.number().min(0),
  name: z.string().optional(),
  contacts: ContactPinSchema.optional(),
  airborne: z.boolean().optional(),
  poses: z.array(PoseInputSchema),
});

export type KeyframeInput = z.infer<typeof KeyframeInputSchema>;

export interface NormalizedKeyframe {
  time: number;
  name: string;
  contacts?: ContactPins;
  airborne?: boolean;
  poses: NormalizedPose[];
}

export const AnimationInputSchema = z.object({
  name: z.string().min(1),
  duration: z.number().positive().optional(),
  loop: z.boolean().optional(),
  priority: z
    .enum(["Core", "Idle", "Movement", "Action", "Action2", "Action3", "Action4"])
    .optional(),
  source: z.string().optional(),
  keyframes: z.array(KeyframeInputSchema).min(1),
});

export const BakeModeSchema = z.enum(["dense", "reduced"]);
export type BakeMode = z.infer<typeof BakeModeSchema>;

export const PhysicsOptionsSchema = z.object({
  gravity: z.number().min(0).max(300).default(38.0),
  autoBalanceCoM: z.boolean().default(true),
  balanceStrength: z.number().min(0).max(1).default(0.65),
  secondaryStiffness: z.number().min(10).max(600).default(190),
  secondaryDamping: z.number().min(1).max(80).default(16),
  anticipationAmount: z.number().min(0).max(1).default(0.25),
  groundSnap: z.boolean().default(true),
  footIK: z.boolean().default(true),
  ballisticArcs: z.boolean().default(true),
  pinFeetHorizontal: z.boolean().default(true),
  conserveAngularMomentum: z.boolean().default(true),
  headStabilization: z.number().min(0).max(1).default(0.6),
});
export type PhysicsOptions = z.infer<typeof PhysicsOptionsSchema>;

export const PhysicsSolveInputSchema = z.object({
  name: z.string().min(1),
  duration: z.number().positive().optional(),
  loop: z.boolean().optional(),
  priority: z
    .enum(["Core", "Idle", "Movement", "Action", "Action2", "Action3", "Action4"])
    .optional(),
  source: z.string().optional(),
  fps: z.number().int().min(12).max(60).default(30),
  bakeMode: BakeModeSchema.optional().default("dense"),
  blockingPoses: z.array(KeyframeInputSchema).min(2),
  physics: PhysicsOptionsSchema.partial().optional(),
});
export type PhysicsSolveInput = z.infer<typeof PhysicsSolveInputSchema>;

export interface SyncedAnimation {
  id: string;
  name: string;
  duration: number;
  loop: boolean;
  priority: string;
  source: string;
  updatedAt: string;
  keyframes: NormalizedKeyframe[];
}

export interface PhysicsFrameReport {
  time: number;
  com: [number, number, number];
  comVelocity: [number, number, number];
  zmp: [number, number];
  supportPolygon: [number, number][];
  inSupportPolygon: boolean;
  grounded: boolean;
  footSlideStuds: number;
  footPinError: number;
  contacts: {
    LeftFoot: boolean;
    RightFoot: boolean;
    LeftHand: boolean;
    RightHand: boolean;
  };
}

export interface PhysicsReport {
  solver: string;
  fps: number;
  bakeMode: BakeMode;
  groundY: number;
  gravity: number;
  options: PhysicsOptions;
  comTrajectory: [number, number, number][];
  supportPolygon: [number, number][];
  footSlideStuds: {
    maxStuds: number;
    avgStuds: number;
  };
  frames: PhysicsFrameReport[];
  momentum: {
    peakLinearSpeed: number;
    peakAngularSpeed: number;
    airborneFrames: number;
    floorPenetrationsPrevented: number;
    comBalanceCorrectionAvgDeg: number;
    maxFootSlideStuds: number;
    avgFootSlideStuds: number;
    zmpStabilityPct: number;
  };
}

export interface PlaybackState {
  playing: boolean;
  currentTime: number;
  speed: number;
  pausedBy: string | null;
  highlightedTimestamp: number | null;
  cameraPreset: CameraAngle;
}

export const StudioConfigSchema = z.object({
  projectName: z.string().min(1),
  placeId: z.string().optional().default("local-studio"),
  rigPath: z.string().min(1),
  animationPath: z.string().min(1),
  syncEndpoint: z.string().url().optional(),
  pollIntervalMs: z.number().int().min(100).max(10000).default(350),
  autoSync: z.boolean().default(true),
  includeSecondaryParts: z.boolean().default(true),
});

export type StudioConfig = z.infer<typeof StudioConfigSchema>;

export interface JointSampleDetail {
  joint: string;
  position: [number, number, number];
  rotationDeg: [number, number, number];
  quaternion: [number, number, number, number];
  angularVelocityDegPerSec: number;
  activeSegment: {
    prevKeyframeTime: number;
    prevKeyframeName: string;
    nextKeyframeTime: number;
    nextKeyframeName: string;
    rawAlpha: number;
    easedAlpha: number;
    easingStyle: EasingStyle;
    easingDirection: EasingDirection;
    startRotationDeg: [number, number, number];
    endRotationDeg: [number, number, number];
    quirkNote?: string;
  } | null;
}

export interface SampledFrameData {
  timestamp: number;
  wrappedTime: number;
  joints: Record<string, JointSampleDetail>;
  activeKeyframeTimes: number[];
}
