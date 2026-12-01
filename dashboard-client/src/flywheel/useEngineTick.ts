import { useEffect, useState } from 'react';

/**
 * Re-renders the calling component on a fixed cadence. The flywheel views read
 * the engine imperatively (canvas drawing), so they only need a cheap ticker
 * instead of subscribing to every telemetry packet.
 */
export function useEngineTick(intervalMs = 250): number {
  const [tick, setTick] = useState(0);

  useEffect(() => {
    const timer = window.setInterval(() => setTick((value) => value + 1), intervalMs);
    return () => window.clearInterval(timer);
  }, [intervalMs]);

  return tick;
}
