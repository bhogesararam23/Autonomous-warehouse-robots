import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { performance } from 'node:perf_hooks';
import {
  buildObstacles,
  GOAL,
  GRID_HEIGHT,
  GRID_WIDTH,
  MAX_PLANNING_TIME,
  planWarehouse,
  SCENARIOS,
  START,
  type MovingObstacle,
  type Point,
} from './src/simulation';

interface BenchmarkWall {
  x: number;
  openingY: number;
}

interface BenchmarkCase {
  id: string;
  kind: 'catalogScenario' | 'customGrid';
  scenarioId?: string;
  gridWidth?: number;
  gridHeight?: number;
  maxPlanningTime?: number;
  start?: Point;
  goal?: Point;
  staticWalls?: BenchmarkWall[];
  movingObstacles?: MovingObstacle[];
}

interface BenchmarkManifest {
  benchmarkVersion: number;
  cases: BenchmarkCase[];
}

interface ResolvedCase {
  id: string;
  gridWidth: number;
  gridHeight: number;
  maxPlanningTime: number;
  start: Point;
  goal: Point;
  obstacles: Set<string>;
  movingObstacles: MovingObstacle[];
}

interface PlanSummary {
  pathLength: number;
  expandedNodes: number;
}

function parseOption(name: string, fallback: number): number {
  const optionIndex = process.argv.indexOf(name);
  if (optionIndex === -1) return fallback;
  const value = Number(process.argv[optionIndex + 1]);
  if (!Number.isInteger(value)) throw new Error(`${name} must be an integer`);
  return value;
}

function resolveCase(raw: BenchmarkCase): ResolvedCase {
  if (raw.kind === 'catalogScenario') {
    const scenario = SCENARIOS.find((candidate) => candidate.id === raw.scenarioId);
    if (!scenario) throw new Error(`Unknown benchmark scenario: ${raw.scenarioId}`);
    return {
      id: raw.id,
      gridWidth: GRID_WIDTH,
      gridHeight: GRID_HEIGHT,
      maxPlanningTime: MAX_PLANNING_TIME,
      start: START,
      goal: GOAL,
      obstacles: buildObstacles(),
      movingObstacles: scenario.movingObstacles,
    };
  }

  if (
    raw.gridWidth === undefined ||
    raw.gridHeight === undefined ||
    raw.maxPlanningTime === undefined ||
    raw.start === undefined ||
    raw.goal === undefined
  ) {
    throw new Error(`Custom benchmark case ${raw.id} is missing grid or endpoint data`);
  }

  const obstacles = new Set<string>();
  for (const wall of raw.staticWalls ?? []) {
    for (let y = 0; y < raw.gridHeight; y += 1) {
      if (y !== wall.openingY) obstacles.add(`${wall.x},${y}`);
    }
  }

  return {
    id: raw.id,
    gridWidth: raw.gridWidth,
    gridHeight: raw.gridHeight,
    maxPlanningTime: raw.maxPlanningTime,
    start: raw.start,
    goal: raw.goal,
    obstacles,
    movingObstacles: raw.movingObstacles ?? [],
  };
}

function plan(caseData: ResolvedCase): PlanSummary {
  const result = planWarehouse(
    caseData.start,
    caseData.goal,
    caseData.obstacles,
    caseData.movingObstacles,
    {
      gridWidth: caseData.gridWidth,
      gridHeight: caseData.gridHeight,
      maxPlanningTime: caseData.maxPlanningTime,
    },
  );
  if (result.status === 'failure') {
    throw new Error(`Benchmark case ${caseData.id} failed: ${result.code}: ${result.message}`);
  }
  return { pathLength: result.path.length - 1, expandedNodes: result.expandedNodes };
}

function percentileNearestRank(samples: number[], percentile: number): number {
  const ordered = [...samples].sort((left, right) => left - right);
  const index = Math.max(0, Math.ceil(percentile * ordered.length) - 1);
  return ordered[index];
}

const fixtureOptionIndex = process.argv.indexOf('--fixtures');
if (fixtureOptionIndex !== -1 && fixtureOptionIndex + 1 >= process.argv.length) {
  throw new Error('--fixtures requires a path');
}
const fixturesPath = resolve(
  process.cwd(),
  fixtureOptionIndex === -1
    ? '../tests/planner_benchmark_cases.json'
    : process.argv[fixtureOptionIndex + 1],
);
const warmups = parseOption('--warmups', 5);
const iterations = parseOption('--iterations', 30);
if (warmups < 0 || iterations < 1) {
  throw new Error('--warmups must be non-negative and --iterations must be positive');
}

const manifest = JSON.parse(readFileSync(fixturesPath, 'utf-8')) as BenchmarkManifest;
if (manifest.benchmarkVersion !== 1) throw new Error('Unsupported benchmark manifest version');

const cases = manifest.cases.map((rawCase) => {
  const caseData = resolveCase(rawCase);
  const expected = plan(caseData);
  const matchesExpected = (observed: PlanSummary) =>
    observed.pathLength === expected.pathLength &&
    observed.expandedNodes === expected.expandedNodes;

  for (let index = 0; index < warmups; index += 1) {
    if (!matchesExpected(plan(caseData))) {
      throw new Error(`Benchmark case ${caseData.id} is not deterministic`);
    }
  }

  const samplesMs: number[] = [];
  for (let index = 0; index < iterations; index += 1) {
    const started = performance.now();
    const observed = plan(caseData);
    samplesMs.push(performance.now() - started);
    if (!matchesExpected(observed)) {
      throw new Error(`Benchmark case ${caseData.id} is not deterministic`);
    }
  }

  return {
    id: caseData.id,
    grid: { width: caseData.gridWidth, height: caseData.gridHeight },
    p50Ms: percentileNearestRank(samplesMs, 0.5),
    p95Ms: percentileNearestRank(samplesMs, 0.95),
    pathLength: expected.pathLength,
    expandedNodes: expected.expandedNodes,
  };
});

process.stdout.write(
  `${JSON.stringify({
    benchmarkVersion: 1,
    implementation: 'typescript',
    warmups,
    iterations,
    cases,
  })}\n`,
);
