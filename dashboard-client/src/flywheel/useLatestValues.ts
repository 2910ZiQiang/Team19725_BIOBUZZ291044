import { useEffect, useState } from 'react';

import { flywheelEngine } from './engine';
import type { FlywheelSummary } from './engine';
import type { FlywheelSide } from './types';

/** Last finite target/current pair of one flywheel, refreshed at 4 Hz. */
export function useLatestValues(side: FlywheelSide, intervalMs = 250): FlywheelSummary {
  const [values, setValues] = useState<FlywheelSummary>(() => flywheelEngine.latest(side));

  useEffect(() => {
    const update = () => setValues(flywheelEngine.latest(side));
    update();
    const timer = window.setInterval(update, intervalMs);
    return () => window.clearInterval(timer);
  }, [side, intervalMs]);

  return values;
}
