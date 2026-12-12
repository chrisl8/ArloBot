import { existsSync, readFileSync } from 'node:fs';
import { join } from 'node:path';

/** The defaults for every robot, which each robot's own file overrides, as in node/personalData.js. */
export const TEMPLATE_FILE = join(
  import.meta.dirname,
  '../../../scripts/dotarlobot/personalDataForBehavior.json',
);

const readObject = (file: string): Record<string, unknown> => {
  const value: unknown = JSON.parse(readFileSync(file, 'utf8'));
  if (typeof value !== 'object' || value === null || Array.isArray(value)) {
    throw new Error('it is not a JSON object');
  }
  return value as Record<string, unknown>;
};

const isMinutes = (value: unknown): value is number =>
  typeof value === 'number' && Number.isFinite(value) && value >= 0;

/**
 * idleTimeoutInMinutes from the robot's personalDataForBehavior.json, or from the template.
 * A broken file must not keep the server, and so STOP, from starting: it falls back to the template.
 */
export function readIdleMinutes(
  personalFile: string | null,
  templateFile = TEMPLATE_FILE,
): number {
  const fallback = readObject(templateFile).idleTimeoutInMinutes;
  if (!isMinutes(fallback)) {
    throw new Error(`${templateFile} has no valid idleTimeoutInMinutes`);
  }
  if (personalFile === null || !existsSync(personalFile)) {
    return fallback;
  }
  try {
    const value = readObject(personalFile).idleTimeoutInMinutes;
    if (value === undefined) {
      return fallback;
    }
    if (!isMinutes(value)) {
      throw new Error(
        `idleTimeoutInMinutes must be 0 or more, not ${JSON.stringify(value)}`,
      );
    }
    return value;
  } catch (error) {
    console.error(
      `Using idleTimeoutInMinutes ${fallback} from the template, because ${personalFile} can't be used: ${error instanceof Error ? error.message : String(error)}`,
    );
    return fallback;
  }
}
